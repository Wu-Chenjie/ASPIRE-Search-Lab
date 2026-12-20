"""Telemetry recording, RGB-D debug snapshots, and result.json assembly."""
import hashlib
from io import BytesIO
import json
import math
import tarfile

import numpy as np

SAMPLED_KINDS = frozenset({
    "flight",
    "execution",
    "estimated_odometry",
    "estimator_fusion",
    "tracks",
    "semantic",
})
STATE_FIELDS = {
    "flight": ("armed", "offboard", "flight_session_fault", "failsafe_latched"),
    "execution": ("ready", "reason", "safety_fault"),
}


def compact_track_report(row):
    fields = ("id", "state", "visual_state", "localization_state", "xyz")
    return dict(
        row,
        tracks=[{key: track[key] for key in fields if key in track} for track in row["tracks"]],
    )


def archive_runtime_source(root, out, warn):
    source_hashes = {}
    try:
        with tarfile.open(out / "runtime-source.tar.gz", "x:gz") as archive:
            for folder in (root / "tools", root / "src"):
                for path in folder.rglob("*"):
                    if path.suffix not in (".py", ".cpp", ".hpp", ".sh") or not path.is_file():
                        continue
                    name = str(path.relative_to(root))
                    raw = path.read_bytes()
                    info = archive.gettarinfo(str(path), arcname=name)
                    if info.isfile():
                        info.size = len(raw)
                    archive.addfile(info, BytesIO(raw) if info.isfile() else None)
                    source_hashes[name] = hashlib.sha256(raw).hexdigest()
    except (OSError, tarfile.TarError) as error:
        source_hashes.clear()
        warn("runtime_source_archive", error)
    return source_hashes


class TelemetryRecorder:
    def __init__(self, out, compact_evidence, started, time_mod, diagnostics, warn):
        self.compact_evidence = compact_evidence
        self.started = started
        self.time_mod = time_mod
        self.diagnostics = diagnostics
        self.warn = warn
        self.counts = {}
        self.last = {}
        self.last_written = {}
        try:
            self.stream = (out / "telemetry.jsonl").open("x", buffering=1)
        except OSError as error:
            warn("telemetry_write", error)
            self.stream = None

    def record(self, kind, row):
        previous_row = self.last.get(kind, {})
        self.counts[kind] = self.counts.get(kind, 0) + 1
        self.last[kind] = row
        if self.stream is None or "telemetry_write" in self.diagnostics:
            return
        wall_s = self.time_mod.monotonic() - self.started
        if self.compact_evidence and kind in SAMPLED_KINDS:
            state_changed = any(
                row.get(key) != previous_row.get(key) for key in STATE_FIELDS.get(kind, ())
            )
            if wall_s - self.last_written.get(kind, -math.inf) < 1 and not state_changed:
                return
            self.last_written[kind] = wall_s
            if kind == "tracks":
                row = compact_track_report(row)
        try:
            self.stream.write(json.dumps(dict(kind=kind, wall_s=wall_s, data=row)) + "\n")
        except OSError as error:
            self.warn("telemetry_write", error)

    def record_message(self, kind, message):
        try:
            row = json.loads(message.data)
            if kind in ("flight", "execution") and not isinstance(row, dict):
                raise ValueError("Expected a telemetry object")
        except ValueError as error:
            self.warn(kind + "_telemetry", error)
            return
        self.record(kind, row)

    def close(self):
        if self.stream is None:
            return
        try:
            self.stream.close()
        except OSError as error:
            self.warn("telemetry_write", error)


def save_rgbd_snapshot(out, frame_count, ns, frames, pose, cv2, warn):
    try:
        rgb, depth, ri, di = (frames[k][ns] for k in ("rgb", "depth", "ri", "di"))
        if rgb.encoding not in ("rgb8", "bgr8") or depth.encoding != "32FC1":
            raise ValueError(f"Unsupported snapshot encoding {rgb.encoding}/{depth.encoding}")
        rgb_data = np.ndarray(
            (rgb.height, rgb.width, 3), np.uint8, bytes(rgb.data), strides=(rgb.step, 3, 1)
        ).copy()
        depth_data = np.ndarray(
            (depth.height, depth.width),
            np.dtype(">f4" if depth.is_bigendian else "<f4"),
            bytes(depth.data),
            strides=(depth.step, 4),
        ).copy()
        np.savez_compressed(
            out / f"rgbd-{frame_count:03}.npz",
            rgb=rgb_data,
            depth=depth_data,
            k=np.array(di.k),
            rgb_k=np.array(ri.k),
            stamp_ns=ns,
            base_position=pose[0],
            base_quaternion=pose[1].as_quat(),
            pose_bracket=pose[2],
        )
        image = rgb_data[:, :, ::-1] if rgb.encoding == "rgb8" else rgb_data
        if not cv2.imwrite(str(out / f"rgbd-{frame_count:03}.png"), image):
            raise OSError("Could not write RGB snapshot")
    except (OSError, TypeError, ValueError, cv2.error) as error:
        warn("rgbd_snapshot", error)
        return False
    return True


def build_result_report(
    *,
    args,
    cfg,
    build,
    guard_report,
    cpu_profile,
    startup_watchdog,
    deferred_started,
    requested_rtf,
    rtf,
    wall_watchdog_seconds,
    wall_s,
    budget_end_sim,
    mission_completed,
    telemetry,
    path_m,
    max_z,
    failure,
    unexpected_exits,
    cleanup,
    frame_count,
    source_hashes,
    native_hash,
    px4_hash,
    weights_sha256,
    manifest_sha256,
    requested_cpu_profile,
    diagnostics,
):
    return dict(
        gazebo_shutdown_guard=guard_report,
        cpu_profile=cpu_profile.report(),
        startup=startup_watchdog.report(),
        deferred_graph_started=deferred_started,
        bearing_bias=args.bearing_bias,
        confirmation_mode=cfg["confirmation_mode"],
        execution_safety=cfg["execution_safety"],
        px4_build=str(build),
        requested_sim_real_time_factor=requested_rtf,
        effective_sim_real_time_factor=rtf,
        harness_wall_watchdog_seconds=args.wall_watchdog_seconds,
        effective_harness_wall_watchdog_seconds=wall_watchdog_seconds,
        scope=(
            "PX4 SITL dynamics, EKF2 estimated odometry, original guarded executor "
            "and native RACER FSM; GNSS-aided simulation, not indoor localization acceptance"
        ),
        wall_s=wall_s,
        budget_clock=args.budget_clock,
        budget_seconds=args.seconds,
        budget_end_sim=budget_end_sim,
        mission_completed=mission_completed,
        counts=telemetry.counts,
        last=telemetry.last,
        estimated_path_m=path_m,
        max_estimated_height_m=max_z,
        error=failure,
        unexpected_exits=unexpected_exits,
        cleanup=cleanup,
        layout=args.layout,
        performance_profile=args.performance,
        negative=args.negative,
        stop_and_plan=cfg["stop_and_plan"],
        no_path_recovery=args.recover_no_path,
        record_video=args.record_video,
        no_perception=args.no_perception,
        detector=args.detector,
        detector_python_path=args.detector_python_path,
        segmentation_weights_sha256=weights_sha256,
        detector_manifest_sha256=manifest_sha256,
        vertical_samples=args.vertical_samples,
        prepared_scene=str(args.prepared) if args.prepared else None,
        captured_pairs=frame_count,
        code_sha256=source_hashes,
        native_binary_sha256=native_hash,
        px4_binary_sha256=px4_hash,
        seed=args.seed,
        evidence_mode="compact" if args.compact_evidence else "full",
        requested_cpu_profile=requested_cpu_profile,
        diagnostics=diagnostics,
    )
