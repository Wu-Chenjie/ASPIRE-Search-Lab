"""CLI parsing, scene validation, and runtime configuration for SITL launches."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

from aspire_camera.gazebo import set_text
from aspire_interfaces.envelope import MASK_DETECTORS
from aspire_planning.static_pair import (
    apply_static_settings,
    common_runtime_digest,
    static_feature_options,
)
from core.planning.execution_safety import (
    EXECUTION_PROFILE_ENV,
    SITL_FRONTIER_PROFILE,
    SITL_RELAXED_PROFILE,
)
from tools.scenarios.bundle import PERFORMANCE_PROFILES, scene


def build_arg_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument(
        "--sitl-frontier-execution",
        action="store_true",
        help="SITL frontier geometry and finer certified stop candidates",
    )
    profile.add_argument(
        "--sitl-relaxed-execution",
        action="store_true",
        help="Compare relaxed in-flight geometry and tracking triggers using PX4 SITL",
    )
    parser.add_argument("--seed", type=int, default=123, help="Gazebo random seed")
    parser.add_argument(
        "--require-static-pair",
        action="store_true",
        help="Reject disabled or incomplete static experiments",
    )
    parser.add_argument("--scene-spec", type=Path, help="D-owned indoor scene JSON")
    parser.add_argument("--prepared", type=Path, help="Generated flyable scene directory")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--static-guidance-settings",
        type=Path,
        help="Validated common static settings JSON for both arms; --bearing-bias selects guided",
    )
    parser.add_argument("--px4-build", type=Path, help="Isolated verified PX4 SITL build directory")
    parser.add_argument(
        "--sim-real-time-factor",
        type=float,
        help="Diagnostic pacing only; physics timestep stays unchanged",
    )
    parser.add_argument(
        "--wall-watchdog-seconds",
        type=float,
        help="Explicit harness wall budget for slow simulation; never changes flight guards",
    )
    parser.add_argument("--external", type=Path, default=Path("/planner/external"))
    parser.add_argument("--seconds", type=float, default=240)
    parser.add_argument("--budget-clock", choices=["wall", "sim"], default="wall")
    parser.add_argument("--negative", action="store_true")
    parser.add_argument(
        "--confirmation-mode",
        choices=["", "decoupled", "registry"],
        default="registry",
        help="Explicit decoupled confirmation mode (default: registry)",
    )
    parser.add_argument(
        "--bearing-bias",
        action="store_true",
        help="Opt-in bounded RGB bearing utility in native RACER candidate ranking",
    )
    parser.add_argument(
        "--stop-and-plan",
        action="store_true",
        help="Wait for measured trajectory completion before replanning",
    )
    parser.add_argument("--recover-no-path", action="store_true")
    parser.add_argument(
        "--layout",
        default="original",
        help="Named start from the scene specification",
    )
    parser.add_argument("--performance", choices=PERFORMANCE_PROFILES, default="legacy")
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--record-video", action="store_true")
    parser.add_argument("--record-debug-evidence", action="store_true")
    parser.add_argument(
        "--compact-evidence",
        action="store_true",
        help="Sample routine telemetry and omit bulk diagnostic data",
    )
    parser.add_argument("--no-perception", action="store_true")
    parser.add_argument(
        "--vertical-samples",
        action="store_true",
        help="Opt-in native viewpoint altitude sampling",
    )
    parser.add_argument("--detector", choices=list(MASK_DETECTORS), default="rfdetr-seg-nano")
    parser.add_argument("--segmentation-weights", default="")
    parser.add_argument(
        "--detector-manifest",
        type=Path,
        help="Local JSON manifest for the YOLO segmentation weights and runtime",
    )
    parser.add_argument("--detector-python-path", default="")
    parser.add_argument(
        "--min-rgb-period-s",
        type=float,
        default=0.2,
        help="Minimum spacing between inferred RGB captures; 0 keeps every newest frame only",
    )
    parser.add_argument(
        "--map-projection-stride",
        type=int,
        default=8,
        help="Depth projection pixel stride for the mapper; 4 densifies narrow obstacles",
    )
    return parser


def validate_flight_scene(out, config):
    if config.get("manual_camera_test"):
        raise ValueError("Refuse static sensor rig for flight")
    world = ET.parse(out / "scene.sdf").find("world")
    if world is None:
        return  # Scene pacing validation reports a missing world.
    vehicles = {vehicle["model"] for vehicle in config["vehicles"] if "model" in vehicle}
    static = {}
    for model in world.findall("model"):
        if model.get("name") in vehicles:
            static[model.get("name")] = model.findtext("static", "false")
    for include in world.findall("include"):
        uri = include.findtext("uri", "")
        name = include.findtext("name") or uri.rstrip("/").rsplit("/", 1)[-1]
        if name not in vehicles:
            continue
        override = include.findtext("static")
        if override is not None:
            static[name] = override
        elif uri.startswith("model://"):
            model_path = out / "models" / uri.removeprefix("model://") / "model.sdf"
            if (
                model_path.resolve().is_relative_to((out / "models").resolve())
                and model_path.is_file()
            ):
                static[name] = ET.parse(model_path).findtext("model/static", "false")
    if any(value.strip().lower() in ("true", "1") for value in static.values()):
        raise ValueError("Refuse static aircraft model for flight")


def scene_real_time_factor(path, requested, execution_safety):
    """Return the requested and effective rates after configuring the output SDF."""
    tree = ET.parse(path)
    world = tree.find("world")
    if world is None:
        raise ValueError("Scene has no world")
    physics = world.find("physics")
    if requested is not None and physics is None:
        physics = ET.SubElement(world, "physics", name="default_physics", type="ode")
        set_text(physics, "max_step_size", "0.001")
    factor = physics.find("real_time_factor") if physics is not None else None
    requested_rtf = 1.0 if requested is None else requested
    if requested is None and factor is not None:
        value = factor.text or ""
        try:
            if len(factor):
                raise ValueError
            requested_rtf = float(value)
        except ValueError as error:
            raise ValueError("Expected a numeric physics real_time_factor") from error
    if not math.isfinite(requested_rtf):
        raise ValueError("Physics real_time_factor must be finite")

    effective_rtf = requested_rtf
    if execution_safety and physics is not None:
        step = float(physics.findtext("max_step_size", "0.001"))
        # Harmonic disables pacing below 1e-9 and stores its pacing period as
        # signed int nanoseconds. Use a period that can bound wall-time checks.
        if not 1.0e-9 <= step < 2**31 / 1.0e9:
            raise ValueError("Physics max_step_size is outside the supported pacing range")
        if not 1.0e-9 <= requested_rtf <= 1.0 or int(step * 1.0e9) / requested_rtf >= 2**31:
            effective_rtf = 1.0
    if requested is not None or effective_rtf != requested_rtf:
        set_text(physics, "real_time_factor", effective_rtf)
        tree.write(path)
    return requested_rtf, effective_rtf


def validate_cli_args(parser, args, warn):
    if args.require_static_pair and (
        not args.static_guidance_settings
        or not args.rviz
        or not args.record_debug_evidence
        or args.compact_evidence
        or args.no_perception
        or args.confirmation_mode != "registry"
    ):
        parser.error("Static experiment requires settings, RViz, full debug evidence and registry")
    if args.prepared and args.scene_spec:
        parser.error("choose either --prepared or --scene-spec")
    if args.detector_manifest is not None and (
        args.no_perception or args.detector != "yolo11n-seg" or not args.segmentation_weights
    ):
        parser.error(
            "--detector-manifest requires enabled perception, --detector yolo11n-seg "
            "and --segmentation-weights"
        )
    bundle = None
    if args.prepared and (args.prepared / "bundle.json").is_file():
        bundle = json.loads((args.prepared / "bundle.json").read_text())
        if bundle.get("version") != 1 or type(bundle.get("negative")) is not bool:
            parser.error("unsupported prepared scene manifest")
        if args.negative and not bundle["negative"]:
            parser.error("--negative conflicts with prepared scene manifest")
        args.negative = bundle["negative"]
    for flag, seconds in (
        ("--seconds", args.seconds),
        ("--wall-watchdog-seconds", args.wall_watchdog_seconds),
    ):
        if seconds is not None and (not math.isfinite(seconds) or seconds < 0):
            parser.error(flag + " must be finite and nonnegative")
    if not math.isfinite(args.min_rgb_period_s) or args.min_rgb_period_s < 0:
        parser.error("--min-rgb-period-s must be finite and nonnegative")
    if not 1 <= args.map_projection_stride <= 16:
        parser.error("--map-projection-stride must be 1..16")

    execution_safety = os.environ.get("RACER_EXECUTION_SAFETY") == "1"
    if args.no_perception and args.confirmation_mode:
        warn("perception", "Confirmation disabled without perception")
        args.confirmation_mode = ""
    if (args.sitl_relaxed_execution or args.sitl_frontier_execution) and not execution_safety:
        warn("execution_profile", "Requested profile unavailable without execution safety")
        args.sitl_frontier_execution = args.sitl_relaxed_execution = False
    os.environ.pop(EXECUTION_PROFILE_ENV, None)
    if args.sitl_frontier_execution:
        os.environ[EXECUTION_PROFILE_ENV] = SITL_FRONTIER_PROFILE
    elif args.sitl_relaxed_execution:
        os.environ[EXECUTION_PROFILE_ENV] = SITL_RELAXED_PROFILE
    return bundle, execution_safety


def prepare_runtime_config(
    parser,
    args,
    bundle,
    execution_safety,
    root,
    out,
    warn,
    weights_sha256,
    manifest_sha256,
    scene_fn=scene,
):
    if args.prepared:
        shutil.copytree(args.prepared / "models", out / "models", symlinks=args.compact_evidence)
        for name in ("scene.sdf", "runtime.json", "bridge.yaml"):
            shutil.copyfile(args.prepared / name, out / name)
        for name in ("scene-audit.json", "evaluation-truth.json", "scene-spec.json", "bundle.json"):
            src = args.prepared / name
            if src.is_file():
                try:
                    shutil.copyfile(src, out / name)
                except OSError as error:
                    warn(name, error)
        cfg = json.loads((out / "runtime.json").read_text())
        if bundle is not None:
            cfg["models"] = str(root / "external/PX4-gazebo-models/models")
        args.layout = cfg["layout"]
        args.performance = cfg["performance_profile"]
    elif args.scene_spec:
        cfg = scene_fn(out, args.negative, args.layout, args.performance, spec_path=args.scene_spec)
    else:
        cfg = scene_fn(out, args.negative, args.layout, args.performance)

    validate_flight_scene(out, cfg)
    requested_rtf, rtf = scene_real_time_factor(
        out / "scene.sdf", args.sim_real_time_factor, execution_safety
    )
    if requested_rtf != rtf:
        warn(
            "sim_real_time_factor",
            f"Using {rtf:g}x for execution safety timing after a request for {requested_rtf:g}x",
        )
    if execution_safety:
        cfg["execution_safety_timing_contract"] = dict(
            physics_real_time_factor=rtf,
            max_sim_to_wall_rate=1.0,
            check_clock="monotonic_wall_upper_bound_at_rtf_le_1",
        )
    if args.performance == "bounded-fast" or args.recover_no_path or (
        execution_safety and len(cfg["vehicles"]) == 1
    ):
        args.stop_and_plan = True
    if execution_safety and len(cfg["vehicles"]) == 1:
        args.recover_no_path = True
        if not args.static_guidance_settings and "racer_min_time" not in cfg and "min_time" not in cfg:
            cfg["racer_min_time"] = False
            cfg.setdefault("racer_feasible_time", True)
    cfg.update(
        bearing_bias=args.bearing_bias,
        confirmation_mode=args.confirmation_mode,
        execution_safety=execution_safety,
        stop_and_plan=args.stop_and_plan,
        no_path_recovery=args.recover_no_path,
        vertical_samples=args.vertical_samples,
        recover_frontiers=args.stop_and_plan,
    )
    if os.environ.get("ASPIRE_NATIVE_MAP_DIRECT_DDS") == "1" or (
        cfg.get("native_frame_source") == "mapper_dds"
    ):
        if execution_safety and len(cfg["vehicles"]) == 1 and os.environ.get("RACER_RECORD_INPUT") != "1":
            cfg["native_frame_source"] = "mapper_dds"
        else:
            warn(
                "native_map_dds",
                "Using mapper observations because direct DDS prerequisites are unavailable",
            )
            cfg["native_frame_source"] = "mapper_observation"

    # Select the profile only from this simulator entry point, never from a
    # reused prepared-scene JSON file.
    cfg.pop("execution_safety_profile", None)
    if args.sitl_frontier_execution:
        cfg["execution_safety_profile"] = SITL_FRONTIER_PROFILE
        cfg["voxel_map"] = dict(cfg.get("voxel_map", {}), legacy_clearance_m=0.50)
    elif args.sitl_relaxed_execution:
        cfg["execution_safety_profile"] = SITL_RELAXED_PROFILE

    if args.static_guidance_settings:
        try:
            if not args.prepared or weights_sha256 is None:
                raise ValueError(
                    "Static paired runs require a prepared scene and explicit detector weights"
                )
            settings = json.loads(args.static_guidance_settings.read_text())
            perception_contract = dict(detector=args.detector, weights_sha256=weights_sha256)
            if manifest_sha256 is not None:
                perception_contract["detector_manifest_sha256"] = manifest_sha256
            perception_contract.update(
                presence_min_confidence=0.7,
                presence_min_frames=5,
                presence_min_span_s=0.8,
            )
            paired = dict(cfg, seed=args.seed, static_perception_contract=perception_contract)
            cfg = apply_static_settings(
                paired,
                settings,
                guided=args.bearing_bias,
                seconds=args.seconds,
                budget_clock=args.budget_clock,
            )
        except (OSError, ValueError, KeyError, TypeError) as error:
            warn("static_pair", error)
            cfg.pop("static_pair", None)
            cfg.update(static_event_replan=False, static_cancel_enabled=False, static_moving_c2=False)

    session = (
        str(int.from_bytes(os.urandom(6), "big") or 1)
        if cfg.get("static_cancel_enabled") is True
        else ""
    )
    options = static_feature_options(dict(cfg, static_cancel_session=session))
    static_switches = (
        "static_event_audit",
        "static_event_replan",
        "static_weak_enabled",
        "static_cancel_enabled",
        "static_moving_c2",
    )
    disabled = [key for key in static_switches if cfg.get(key) and not options[key]]
    if disabled:
        warn("static_features", "Unavailable: " + ", ".join(disabled))
        cfg.pop("static_pair", None)
    for key in cfg.keys() & options.keys():
        cfg[key] = options[key]
    cfg.pop("static_cancel_session", None)
    if cfg.get("static_pair"):
        cfg["static_pair"]["common_runtime_sha256"] = common_runtime_digest(cfg)
    if args.require_static_pair and (
        not cfg.get("static_pair")
        or not cfg.get("static_event_audit")
        or cfg.get("static_event_replan") != args.bearing_bias
        or cfg.get("static_review_policy") not in ("unlimited", "fixed", "bounded")
    ):
        parser.error("Requested static pair or review policy did not take effect")

    if options["static_cancel_session"]:
        session = options["static_cancel_session"]
        os.environ["RACER_STATIC_CANCEL_SESSION"] = session
        try:
            (out / "static-cancellation-session.json").write_text(
                json.dumps(dict(session=session, scope="per-run namespace, not authorization"))
            )
        except OSError as error:
            warn("static_cancel_session_record", error)
    else:
        os.environ.pop("RACER_STATIC_CANCEL_SESSION", None)

    if options["static_moving_c2"]:
        os.environ["RACER_STATIC_MOVING_C2"] = "1"
    else:
        os.environ.pop("RACER_STATIC_MOVING_C2", None)

    (out / "runtime.json").write_text(json.dumps(cfg, indent=2))
    return cfg, requested_rtf, rtf
