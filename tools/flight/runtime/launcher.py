"""Process launch helpers for RViz, PX4 startup, and perception node commands."""
import os
import sys
import yaml

from aspire_interfaces.envelope import MASK_DETECTORS
from tools.flight.runtime.logger_configuration import install_logger_topics

OPTIONAL_PROCESSES = frozenset({
    "rviz",
    "x11vnc",
    "websockify",
    "display",
    "map_display",
    "evaluation",
    "continuous_rgb",
    "person_search",
})


def build_rviz_config(root, out, cfg, args):
    rviz_cfg = yaml.safe_load((root / "config/search.rviz").read_text())
    # Bound visualization work on the software-rendered local container.
    # This changes only the display, never mapper input or occupancy.
    manager = rviz_cfg["Visualization Manager"]
    manager["Global Options"]["Frame Rate"] = 5
    manager["Tools"] = [{"Class": "rviz_default_plugins/MoveCamera"}]
    displays = manager["Displays"]
    if cfg["execution_safety"]:
        displays.insert(
            1,
            {
                "Class": "rviz_default_plugins/PointCloud2",
                "Name": "Accumulated occupancy",
                "Enabled": False,
                "Style": "Points",
                "Size (Pixels)": 4,
                "Color Transformer": "AxisColor",
                "Axis": "Z",
                "Decay Time": 0,
                "Topic": {
                    "Value": "/search/mapped_cloud",
                    "Reliability Policy": "Reliable",
                    "Durability Policy": "Transient Local",
                    "Depth": 1,
                },
            },
        )
    for display in displays:
        if (
            args.confirmation_mode == "registry"
            and display.get("Topic", {}).get("Value") == "/search/targets"
        ):
            display["Topic"]["Value"] = "/uav0/search/targets"
            display["Name"] = "Persistent presence and visible-surface status"
    view = manager["Views"]["Current"]
    start_xyz = cfg["fleet_starts"][0]
    view["Focal Point"] = dict(zip(("X", "Y", "Z"), map(float, start_xyz)))
    view["Distance"] = 22.0 if args.prepared else 11.0
    if args.detector in MASK_DETECTORS and not args.no_perception:
        raw_rgb = next(d for d in displays if d["Name"] == "Actual RGB")
        displays.append(
            dict(
                raw_rgb,
                Name="Person masks and boxes",
                Enabled=False,
                Topic=dict(
                    raw_rgb["Topic"],
                    Value="/search/detection_image",
                    **{"Reliability Policy": "Reliable"},
                ),
            )
        )
    rviz_path = out / "search.rviz"
    rviz_path.write_text(yaml.safe_dump(rviz_cfg))
    return rviz_path


def write_px4_startup(out, build, compact_evidence, warn):
    work = out / "px4_1"
    work.mkdir()
    script = (build / "etc/init.d-posix/rcS").read_text()
    needle = "uxrce_dds_client start -t udp -p $uxrce_dds_port $uxrce_dds_ns"
    if script.count(needle) != 1:
        raise ValueError("Review changed PX4 startup")
    if compact_evidence:
        script = script.replace(needle, "param set SDLOG_MODE -1\n" + needle)
    elif os.environ.get("RACER_PX4_LOGGER_TOPICS"):
        try:
            install_logger_topics(work, build, os.environ["RACER_PX4_LOGGER_TOPICS"])
        except (OSError, ValueError) as error:
            warn("px4_logger_configuration", error)
    startup = work / "startup.sh"
    startup.write_text(
        script.replace(needle, "param set UXRCE_DDS_SYNCT 0\n" + needle)
        + "\nparam set COM_RC_IN_MODE 4"
        + "\nparam set NAV_DLL_ACT 0"
        + "\nparam set COM_OF_LOSS_T 0.5"
        + "\nparam set COM_OBL_RC_ACT 4\n"
    )
    return work, startup


def build_perception_command(args, cfg, out, visibility_args):
    detector_args = [
        "-p",
        "detector_backend:=" + args.detector,
        "-p",
        "segmentation_weights:=" + args.segmentation_weights,
    ]
    if args.detector_manifest is not None:
        detector_args += ["-p", f"detector_manifest:={args.detector_manifest}"]
    if cfg.get("static_pair") and args.static_guidance_settings:
        for name, value in cfg["static_perception_contract"].items():
            if name.startswith("presence_"):
                detector_args += ["-p", f"{name}:={value}"]
    command = [
        sys.executable,
        "-m",
        "person_search.node",
        "--ros-args",
        "-p",
        "use_sim_time:=true",
        "-p",
        "require_estimated_pose:=true",
        "-p",
        "confirmation_mode:=" + args.confirmation_mode,
        *detector_args,
        *(["-p", "evidence_dir:=" + str(out / "perception")] if args.record_debug_evidence else []),
        *visibility_args,
        "-p",
        "min_rgb_period_s:=" + repr(args.min_rgb_period_s),
    ]
    env = (
        {"PYTHONPATH": args.detector_python_path + os.pathsep + os.environ.get("PYTHONPATH", "")}
        if args.detector_python_path
        else None
    )
    return command, env
