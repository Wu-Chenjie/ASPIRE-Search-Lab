#!/usr/bin/env python3
"""Local SITL only: original PX4 EKF2/guards/executor, native ROS 2 RACER.

No model pose service, oracle pose, or scene geometry enters decision nodes.
Scene truth is written separately solely for subsequent evaluation.
"""
from contextlib import suppress
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "src"), str(ROOT / "src/annual_planner/src")]

from aspire_camera.gazebo import tf_arguments
from aspire_interfaces import topics
from aspire_interfaces.envelope import motion_environment, voxel_environment
from aspire_interfaces.visibility import visibility_ros_arguments
from tools.flight.runtime.config import (
    build_arg_parser,
    prepare_runtime_config,
    scene_real_time_factor,
    validate_cli_args,
    validate_flight_scene,
)
from tools.flight.runtime.cpu_profile import CPUProfile
from tools.flight.runtime.gazebo_guard import (
    configuration as guard_configuration,
    verify_loaded as verify_guard_loaded,
)
from tools.flight.runtime.gazebo_shutdown import terminate_flight
from tools.flight.runtime.launcher import (
    OPTIONAL_PROCESSES,
    build_perception_command,
    build_rviz_config,
    write_px4_startup,
)
from tools.flight.runtime.run_safety import BootstrapTrackingWatchdog, StartupDeadline
from tools.flight.runtime.telemetry import (
    TelemetryRecorder,
    archive_runtime_source,
    build_result_report,
    compact_track_report,
    save_rgbd_snapshot,
)
from tools.scenarios.bundle import scene

__all__ = [
    "OPTIONAL_PROCESSES",
    "ROOT",
    "compact_track_report",
    "main",
    "scene",
    "scene_real_time_factor",
    "validate_flight_scene",
]


def main():
    parser = build_arg_parser()
    args = parser.parse_args()
    diagnostics = {}

    def warn(kind, reason):
        if kind not in diagnostics:
            diagnostics[kind] = str(reason)
            with suppress(OSError):
                print(f"{kind}: {reason}", file=sys.stderr)

    def evidence_hash(path, kind):
        try:
            return hashlib.sha256(path.read_bytes()).hexdigest()
        except OSError as error:
            warn(kind, error)
            return None

    bundle, execution_safety = validate_cli_args(parser, args, warn)

    manifest_sha256 = None
    if args.detector_manifest is not None:
        # Child processes start in the repository. Resolve model paths from the caller.
        args.detector_manifest = args.detector_manifest.expanduser().absolute()
        args.segmentation_weights = str(Path(args.segmentation_weights).expanduser().absolute())
        manifest_sha256 = evidence_hash(args.detector_manifest, "detector_manifest")
        if manifest_sha256 is None:
            parser.error(f"cannot read --detector-manifest {args.detector_manifest}")
    weights_sha256 = (
        evidence_hash(Path(args.segmentation_weights), "segmentation_weights")
        if args.segmentation_weights
        else None
    )

    requested_cpu_profile = os.environ.get("RACER_CPU_PROFILE", "inherit")
    try:
        cpu_profile = CPUProfile(requested_cpu_profile)
    except (OSError, ValueError) as error:
        warn("cpu_profile", error)
        cpu_profile = CPUProfile()
    try:
        cpu_profile.install_parent()
    except (OSError, RuntimeError) as error:
        warn("cpu_parent_affinity", error)

    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    cfg, requested_rtf, rtf = prepare_runtime_config(
        parser,
        args,
        bundle,
        execution_safety,
        ROOT,
        out,
        warn,
        weights_sha256,
        manifest_sha256,
        scene_fn=scene,
    )
    wall_watchdog_seconds = args.wall_watchdog_seconds
    startup_watchdog = StartupDeadline(real_time_factor=rtf if args.budget_clock == "sim" else 1.0)

    ext = args.external.resolve()
    try:
        visibility_args = visibility_ros_arguments(cfg)
    except (ValueError, TypeError, KeyError) as error:
        warn("visibility_configuration", error)
        visibility_args = []
    try:
        guard_env, guard_report = guard_configuration(out / "scene.sdf")
    except (ValueError, OSError, ET.ParseError) as error:
        guard_env, guard_report = {}, dict(enabled=False, error=str(error))
        warn("gazebo_guard_configuration", error)

    build = (
        args.px4_build.resolve() if args.px4_build else ext / "PX4-Autopilot/build/px4_sitl_default"
    )
    binary = build / "bin/px4"
    agent = ext / "agent_install/bin/MicroXRCEAgent"
    if not binary.is_file() or not agent.is_file():
        raise RuntimeError("Existing local SITL dependencies unavailable")

    os.environ.update(
        DISPLAY=":119",
        LIBGL_ALWAYS_SOFTWARE="1",
        GZ_PARTITION="person_flight_" + out.name,
        ROS_DOMAIN_ID="197",
        ROS_LOCALHOST_ONLY="1",
        ROS_LOG_DIR=str(out / "roslog"),
        PYTHONDONTWRITEBYTECODE="1",
        GZ_SIM_RESOURCE_PATH=os.pathsep.join([
            str(out / "models"),
            cfg["models"],
            str(ROOT / "external/rgbd_scene_assets"),
        ]),
        PX4_GZ_STANDALONE="1",
        PX4_GZ_WORLD="annual",
        HEADLESS="1",
    )
    os.environ.update(motion_environment(cfg))
    os.environ.update(voxel_environment(cfg))
    if execution_safety and len(cfg["vehicles"]) == 1:
        for flag in (
            "ASPIRE_FRONTIER_STEPS",
            "ASPIRE_KNOWN_TRANSIT",
            "ASPIRE_NATIVE_COLLISION_STOP",
            "ASPIRE_FAST_STOP_HANDOFF",
        ):
            os.environ.setdefault(flag, "1")

    from ament_index_python.packages import get_package_prefix

    native_binary = Path(get_package_prefix("racer_core")) / "lib/racer_core/exploration_node"
    native_hash = evidence_hash(native_binary, "native_binary_hash")
    source_hashes = archive_runtime_source(ROOT, out, warn) if args.record_debug_evidence else {}

    children = []
    child_names = {}
    unexpected_exits = []
    observed_exits = set()

    def start(name, cmd, env=None, cwd=None):
        try:
            log = (out / (name + ".log")).open("x")
        except OSError as error:
            warn(name + "_log", error)
            log = subprocess.DEVNULL
        try:
            proc = subprocess.Popen(
                cpu_profile.best_effort_command(name, cmd),
                env=dict(os.environ, **(env or {})),
                cwd=cwd or ROOT,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        except OSError as error:
            if name not in OPTIONAL_PROCESSES:
                raise
            warn(name + "_spawn", error)
            return None
        finally:
            if log != subprocess.DEVNULL:
                try:
                    log.close()
                except OSError as error:
                    warn(name + "_log", error)
        children.append(proc)
        child_names[proc.pid] = name
        try:
            cpu_profile.verify(name, proc)
        except (OSError, RuntimeError) as error:
            warn(name + "_affinity", error)
        return proc

    def check_child_exits():
        for child in children:
            status = child.poll()
            if status is None or child.pid in observed_exits:
                continue
            observed_exits.add(child.pid)
            name = child_names[child.pid]
            exit_report = dict(name=name, pid=child.pid, returncode=status)
            unexpected_exits.append(exit_report)
            if name in OPTIONAL_PROCESSES:
                warn(name + "_exit", status)
            else:
                raise RuntimeError("Owned process exited: " + json.dumps(exit_report))

    import numpy as np
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from px4_msgs.msg import EstimatorStatusFlags
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Empty, Float64MultiArray, String
    from tf2_ros import TransformBroadcaster

    from annual_runtime.px4_bridge_node import px4_topic
    from aspire_camera.poses import PoseHistory
    from aspire_camera.rgbd_alignment import stamp_ns

    cv2 = None
    if args.record_debug_evidence:
        try:
            import cv2
        except (ImportError, OSError) as error:
            warn("rgbd_snapshot", error)

    rclpy.init()
    node = rclpy.create_node("flight_evidence")
    node.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    tf = TransformBroadcaster(node)
    pose_history = PoseHistory() if args.record_debug_evidence else None
    captures = {"rgb": set(), "depth": set(), "masks": set()}
    last_map = None
    if args.require_static_pair:
        def fused_map(message):
            nonlocal last_map
            if message.data[1] <= args.seconds and node.get_clock().now().nanoseconds <= args.seconds * 1e9:
                last_map = message

        node.create_subscription(Float64MultiArray, "/baseline/safety_map_0", fused_map, 1)
        node.create_subscription(
            String,
            topics.PERSON_MASKS,
            lambda message: captures["masks"].add(json.loads(message.data)["stamp_ns"]),
            100,
        )

    frames = {k: {} for k in ("rgb", "depth", "ri", "di")}
    last_frame = -1e9
    frame_count = 0
    if args.record_debug_evidence:
        def image_received(key, msg):
            if args.require_static_pair and key in captures:
                captures[key].add(stamp_ns(msg.header))
            q = frames[key]
            q[stamp_ns(msg.header)] = msg
            while len(q) > 30:
                del q[min(q)]

        for key, kind, stream, channel in (
            ("rgb", Image, "rgb", "image"),
            ("depth", Image, "depth", "image"),
            ("ri", CameraInfo, "rgb", "camera_info"),
            ("di", CameraInfo, "depth", "camera_info"),
        ):
            topic = topics.camera_topic(0, stream, channel)
            node.create_subscription(kind, topic, lambda m, k=key: image_received(k, m), qos_profile_sensor_data)

    started = time.monotonic()
    telemetry = TelemetryRecorder(out, args.compact_evidence, started, time, diagnostics, warn)
    previous = None
    path_m = 0.0
    max_z = 0.0
    last_log = -1.0
    failure = None
    mission_failure = None
    mission_completed = False
    budget_exhausted = False
    budget_end_sim = 0.0
    bootstrap_watchdog = BootstrapTrackingWatchdog()
    deferred_started = False

    if args.recover_no_path or cfg["stop_and_plan"]:
        node.create_subscription(
            Empty,
            "/baseline/return_blocked_0",
            lambda _: telemetry.record("return_blocked", {"reason": "no_authorized_return_route"}),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
    if len(cfg["vehicles"]) == 1:
        node.create_subscription(
            Empty,
            "/baseline/return_completed_0",
            lambda _: telemetry.record(
                "return_completed",
                {
                    "reason": "home_pose_and_execution_complete",
                    "sim_s": node.get_clock().now().nanoseconds * 1e-9,
                },
            ),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def odom(msg):
        nonlocal previous, path_m, max_z, last_log
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if pose_history is not None:
            pose_history.add(stamp_ns(msg.header) * 1e-9, [pos.x, pos.y, pos.z], [q.x, q.y, q.z, q.w])
        t = TransformStamped()
        t.header = msg.header
        t.header.frame_id = "map"
        t.child_frame_id = "drone_0/base_link"
        t.transform.translation.x = pos.x
        t.transform.translation.y = pos.y
        t.transform.translation.z = pos.z
        t.transform.rotation = q
        tf.sendTransform(t)
        xyz = [pos.x, pos.y, pos.z]
        max_z = max(max_z, pos.z)
        if previous is not None:
            path_m += math.dist(xyz, previous)
        previous = xyz
        now = time.monotonic()
        if now - last_log > 0.2:
            telemetry.record(
                "estimated_odometry",
                dict(
                    stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                    xyz=xyz,
                    quaternion=[q.x, q.y, q.z, q.w],
                ),
            )
            last_log = now

    node.create_subscription(Odometry, "/drone_0/estimated_odometry", odom, qos_profile_sensor_data)
    node.create_subscription(
        EstimatorStatusFlags,
        px4_topic("/px4_1/fmu", "out", "estimator_status_flags", EstimatorStatusFlags),
        lambda m: telemetry.record(
            "estimator_fusion",
            {
                k: bool(getattr(m, k))
                for k in (
                    "cs_gnss_pos",
                    "cs_gnss_vel",
                    "cs_gps_hgt",
                    "cs_ev_pos",
                    "cs_ev_hgt",
                    "cs_ev_yaw",
                    "cs_baro_hgt",
                )
                if hasattr(m, k)
            },
        ),
        qos_profile_sensor_data,
    )

    evidence_topics = [
        ("flight", "/drone_0/flight_status", qos_profile_sensor_data),
        (
            "execution",
            topics.view_execution(0),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        ),
        ("tracks", "/search/tracks", 10),
        ("semantic", "/search/semantic_candidates", 10),
        ("presence_event", "/search/presence_events", 30),
        ("bearing_decision", "/search/bearing_decision", 100),
        ("target_summary", "/search/target_summary", 100),
    ]
    if not args.compact_evidence:
        evidence_topics += [
            ("bearing", "/search/bearings", 30),
            ("person_records", "/uav0/search/person_records", 100),
            ("target_registry_events", "/uav0/search/target_registry_events", 100),
            ("target_sync", "/search/target_sync_request", 100),
        ]
    for kind, topic, qos in evidence_topics:
        node.create_subscription(String, topic, lambda m, k=kind: telemetry.record_message(k, m), qos)
    if args.record_debug_evidence:
        node.create_subscription(
            String,
            "/search/perception_timing",
            lambda m: telemetry.record_message("perception_timing", m),
            10,
        )
    if os.environ.get("ASPIRE_SAFETY_MAP_TIMING") == "1":
        for kind in ("static_cancel", "static_cancel_ack", "execution_feedback"):
            topic = "feedback" if kind == "execution_feedback" else kind
            node.create_subscription(
                Float64MultiArray,
                f"/baseline/{topic}_0",
                lambda m, k=kind: telemetry.record(
                    k, dict(data=list(m.data), sim_ns=node.get_clock().now().nanoseconds)
                ),
                100,
            )
        node.create_subscription(
            String,
            topics.target_observations("uav0"),
            lambda m: telemetry.record_message("target_observations", m),
            100,
        )

    def start_viewer():
        rviz_path = build_rviz_config(ROOT, out, cfg, args)
        viewer_display = os.environ.get("ASPIRE_RVIZ_DISPLAY")
        rviz_args = ["rviz2", "-d", str(rviz_path), "--ros-args", "-p", "use_sim_time:=true"]
        if viewer_display:
            start("rviz", rviz_args, env={"DISPLAY": viewer_display})
        else:
            start("rviz", rviz_args, env={"QT_QPA_PLATFORM": "xcb"})
            start(
                "x11vnc",
                [
                    "env",
                    "-u",
                    "WAYLAND_DISPLAY",
                    "-u",
                    "WAYLAND_SOCKET",
                    "x11vnc",
                    "-display",
                    ":119",
                    "-localhost",
                    "-rfbport",
                    "5901",
                    "-nopw",
                    "-forever",
                    "-shared",
                ],
            )
            start(
                "websockify",
                ["websockify", "--web=/usr/share/novnc", "127.0.0.1:18680", "127.0.0.1:5901"],
            )
        start("display", [sys.executable, "-m", "tools.flight.runtime.visualization"])
        start("map_display", [sys.executable, "-m", "tools.flight.runtime.map_display"])

    try:
        start("xvfb", ["Xvfb", ":119", "-screen", "0", "1280x900x24", "-nolisten", "tcp"])
        time.sleep(0.7)
        if args.rviz:
            try:
                start_viewer()
            except (OSError, ValueError, KeyError, TypeError, StopIteration, yaml.YAMLError) as error:
                warn("viewer_configuration", error)
        # Expensive perception/video/native mapping start only after genuine EKF origin and odometry.
        start(
            "evaluation",
            [
                sys.executable,
                "-m",
                "tools.flight.runtime.evaluation_recorder",
                str(out),
                *(["--compact"] if args.compact_evidence else []),
            ],
        )
        start(
            "world_tf",
            [
                "ros2",
                "run",
                "tf2_ros",
                "static_transform_publisher",
                "--frame-id",
                "map",
                "--child-frame-id",
                "world",
            ],
        )
        gazebo_proc = start(
            "gazebo",
            ["gz", "sim", "-r", "-s", str(out / "scene.sdf"), "--seed", str(args.seed)],
            env=guard_env,
        )
        if guard_env:
            try:
                verify_guard_loaded(gazebo_proc, guard_report)
            except RuntimeError as error:
                guard_report.update(loaded_verified=False, error=str(error))
                warn("gazebo_guard_load", error)
        start(
            "agent",
            [str(agent), "udp4", "-p", "8888"],
            {"LD_LIBRARY_PATH": str(ext / "agent_install/lib") + ":" + os.environ.get("LD_LIBRARY_PATH", "")},
        )
        start(
            "sensor_bridge",
            [
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                "--ros-args",
                "-p",
                "config_file:=" + str(out / "bridge.yaml"),
            ],
        )
        for i, transform in enumerate(cfg["camera_transforms"]):
            start("tf-" + str(i), ["ros2", "run", "tf2_ros", "static_transform_publisher", *tf_arguments(transform)])

        vehicle = cfg["vehicles"][0]
        work, startup = write_px4_startup(out, build, args.compact_evidence, warn)
        time.sleep(3)
        start(
            "px4",
            [str(binary), "-i", "1", "-d", "-w", str(work), "-s", str(startup), str(build / "etc")],
            dict(
                PX4_SYS_AUTOSTART="4002",
                PX4_SIM_MODEL="gz_x500_depth",
                PX4_GZ_MODEL_NAME=vehicle["model"],
                PX4_PARAM_EKF2_GPS_DELAY="0",
                PX4_PARAM_SENS_EN_MAGSIM="1",
                PX4_PARAM_EKF2_MAG_TYPE="6",
            ),
            str(work),
        )
        params = dict(
            use_sim_time=True,
            static_pair=bool(cfg.get("static_pair")),
            drone_id=0,
            px4_instance=1,
            bounds=json.dumps(cfg["bounds"]),
            fleet_starts=json.dumps(cfg["fleet_starts"]),
            start=json.dumps(vehicle["start"]),
            spawn=json.dumps(vehicle["spawn"]),
            initial_position=json.dumps(vehicle["initial_position"]),
            origin_calibration_s=1.5,
            require_depth_odometry=False,
            sitl_auto_arm=True,
            publish_native_frames=True,
            publish_native_dds=cfg.get("native_frame_source") == "mapper_dds",
            bootstrap_altitudes=json.dumps(cfg["bootstrap_altitudes"]),
            control_timing_dir=str(out / "timing") if args.record_debug_evidence else "",
            safety_flight_limits=json.dumps(cfg.get("racer_flight_limits")),
            execution_safety_dir=str(out / "execution-safety") if args.record_debug_evidence else "",
        )
        paramfile = out / "nodes.yaml"
        paramfile.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
        start(
            "px4_bridge_node",
            [sys.executable, "-m", "annual_runtime.px4_bridge_node", "--ros-args", "--params-file", str(paramfile)],
        )

        def start_search_graph():
            for name in ("pointcloud_mapping_node", "view_executor_node"):
                stride_args = (
                    ["-p", "projection_stride:=" + str(args.map_projection_stride)]
                    if name == "pointcloud_mapping_node"
                    else []
                )
                start(
                    name,
                    [sys.executable, "-m", "annual_runtime." + name, "--ros-args", "--params-file", str(paramfile), *stride_args],
                )
            start(
                "racer_adapter",
                [
                    sys.executable,
                    "-m",
                    "tools.research.frontier_baselines.live_ros2",
                    "--runtime",
                    str(out / "runtime.json"),
                    "--output",
                    str(out / "flight"),
                    "--transport",
                    "dds",
                ],
            )
            if not args.no_perception:
                perception_cmd, perception_env = build_perception_command(args, cfg, out, visibility_args)
                start("person_search", perception_cmd, env=perception_env)
            if args.record_video:
                start("continuous_rgb", [sys.executable, "-m", "tools.flight.runtime.video_recorder", str(out)])

        while True:
            elapsed = time.monotonic() - started
            budget_end_sim = node.get_clock().now().nanoseconds * 1e-9
            check_child_exits()
            if (elapsed if args.budget_clock == "wall" else budget_end_sim) >= args.seconds:
                budget_exhausted = True
                break
            if wall_watchdog_seconds is not None and elapsed >= wall_watchdog_seconds:
                raise RuntimeError("Explicit wall watchdog exceeded")
            rclpy.spin_once(node, timeout_sec=0.01)
            if "return_blocked" in telemetry.last:
                mission_failure = mission_failure or "Return blocked: no authorized route home"
                break
            if "return_completed" in telemetry.last:
                mission_completed = True
                break
            if not rclpy.ok():
                raise KeyboardInterrupt
            startup_error = startup_watchdog.observe(
                budget_end_sim,
                elapsed,
                telemetry.last.get("estimated_odometry"),
                telemetry.last.get("flight", {}),
                telemetry.last.get("execution", {}),
            )
            if startup_error:
                warn("startup_ready" if startup_watchdog.has_odometry else "startup_odometry", startup_error)
            if startup_watchdog.has_odometry and not deferred_started:
                telemetry.record(
                    "startup",
                    dict(event="validated_odometry_start_deferred_graph", **startup_watchdog.report()),
                )
                start_search_graph()
                deferred_started = True
            safety_fault = telemetry.last.get("execution", {}).get("safety_fault")
            if safety_fault:
                warn("execution_safety_fault", safety_fault)
                mission_failure = mission_failure or f"Execution safety fault: {safety_fault}"
            flight_fault = telemetry.last.get("flight", {}).get("flight_session_fault")
            if flight_fault:
                warn("flight_session_fault", flight_fault)
                mission_failure = mission_failure or f"Latched flight fault: {flight_fault}"
            if args.prepared and "execution" in telemetry.last:
                safety_error = bootstrap_watchdog.observe(telemetry.last["execution"])
                if safety_error:
                    warn("bootstrap_tracking", safety_error)
            if (
                args.record_debug_evidence
                and cv2 is not None
                and time.monotonic() - last_frame > 5.0
                and (common := frames["rgb"].keys() & frames["depth"].keys() & frames["ri"].keys() & frames["di"].keys())
            ):
                ns = max(common)
                pose = pose_history.at(ns * 1e-9)
                if pose is not None:
                    last_frame = time.monotonic()
                    if save_rgbd_snapshot(out, frame_count, ns, frames, pose, cv2, warn):
                        frame_count += 1
    except (Exception, KeyboardInterrupt) as error:
        failure = str(error) or type(error).__name__
    finally:
        cleanup = terminate_flight(children, child_names, out, timeout=8)
        allowed_exit = {0, -2, -15, 130, 143}
        abnormal = [
            dict(name=child_names[x["pid"]], phase="cleanup", **x)
            for x in cleanup["direct_returncodes"]
            if x["returncode"] not in allowed_exit
        ]
        unexpected_exits.extend(x for x in abnormal if x["pid"] not in observed_exits)
        critical = [x for x in abnormal if x["name"] not in OPTIONAL_PROCESSES]
        if critical and failure is None:
            if budget_exhausted or mission_completed:
                warn("cleanup_abnormal_exit", json.dumps(critical))
            else:
                failure = "Owned process abnormal exit during cleanup: " + json.dumps(critical)
        if budget_exhausted and args.seconds > 0 and not startup_watchdog.ready:
            reason = (
                "Run budget expired before measured flight readiness"
                if deferred_started
                else "Run budget expired before valid estimated odometry and search startup"
            )
            warn("startup_incomplete", reason)
            mission_failure = mission_failure or reason
        failure = failure or mission_failure
        if args.compact_evidence and "tracks" in telemetry.last:
            telemetry.last["tracks"] = compact_track_report(telemetry.last["tracks"])
        # A cleanup crash must never hide outside the run archive.
        core = ROOT / "core"
        if core.is_file() and core.stat().st_mtime >= time.time() - (time.monotonic() - started) - 1:
            try:
                (out / "cores").mkdir(exist_ok=True)
                shutil.move(str(core), str(out / "cores/core"))
            except OSError as error:
                warn("core_archive", error)
        report = build_result_report(
            args=args,
            cfg=cfg,
            build=build,
            guard_report=guard_report,
            cpu_profile=cpu_profile,
            startup_watchdog=startup_watchdog,
            deferred_started=deferred_started,
            requested_rtf=requested_rtf,
            rtf=rtf,
            wall_watchdog_seconds=wall_watchdog_seconds,
            wall_s=time.monotonic() - started,
            budget_end_sim=budget_end_sim,
            mission_completed=mission_completed,
            telemetry=telemetry,
            path_m=path_m,
            max_z=max_z,
            failure=failure,
            unexpected_exits=unexpected_exits,
            cleanup=cleanup,
            frame_count=frame_count,
            source_hashes=source_hashes,
            native_hash=native_hash,
            px4_hash=evidence_hash(binary, "px4_binary_hash"),
            weights_sha256=weights_sha256,
            manifest_sha256=manifest_sha256,
            requested_cpu_profile=requested_cpu_profile,
            diagnostics=diagnostics,
        )
        if args.require_static_pair:
            np.savez_compressed(
                out / "capture-stamps.npz",
                **{k: np.array(sorted(v), dtype=np.int64) for k, v in captures.items()},
            )
            if last_map is not None:
                data = np.asarray(last_map.data)
                np.savez_compressed(
                    out / "final-map.npz", header=data[:10], states=data[10:].astype(np.uint8)
                )
            else:
                warn("static_map", "No fused map before cutoff")
        telemetry.close()
        try:
            (out / "result.json").write_text(json.dumps(report, indent=2))
        except OSError as error:
            warn("result_write", error)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        with suppress(OSError):
            print(json.dumps({k: v for k, v in report.items() if k not in ("last", "code_sha256")}))
    if failure:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
