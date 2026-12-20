"""Build outside code tree; preserve the verified migrated source snapshot."""
import argparse
import hashlib
from importlib import import_module
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from tools.flight.overlays.optimizer_overlay import replace_once
from tools.racer_ros2.verify import verified_migration


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--map-probe", action="store_true")
    parser.add_argument("--execution-safety", action="store_true")
    parser.add_argument("--consistent-inflation", action="store_true")
    return parser.parse_args()


def configure_cmake(core, args):
    shutil.copyfile(ROOT / "tools/search/native_driver.cpp", core / "native_driver.cpp")
    shutil.copyfile(
        ROOT / "tools/flight/overlays/native_recovery_probe.cpp",
        core / "task_recovery_probe.cpp",
    )
    # The migration manifest already verifies the CMake input before copying.
    cm = (core / "CMakeLists.txt").read_text()
    for anchor, replacement in (
        ("add_executable(exploration_node", "add_library(racer_algorithms OBJECT"),
        ("  src/exploration_manager/exploration_node.cpp\n", ""),
        ("  src/exploration_manager/fast_exploration_fsm.cpp\n", ""),
        ("ament_target_dependencies(exploration_node", "ament_target_dependencies(racer_algorithms"),
        ("target_link_libraries(exploration_node", "target_link_libraries(racer_algorithms"),
    ):
        cm = cm.replace(anchor, replacement)

    extra = """
add_executable(exploration_node src/exploration_manager/exploration_node.cpp src/exploration_manager/fast_exploration_fsm.cpp)
add_executable(search_racer native_driver.cpp)
add_executable(task_recovery_probe task_recovery_probe.cpp)
foreach(target exploration_node search_racer task_recovery_probe)
  target_link_libraries(${target} racer_algorithms)
  ament_target_dependencies(${target} rclcpp racer_interfaces std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs cv_bridge message_filters pcl_conversions ament_index_cpp)
endforeach()
"""
    cm = cm.replace(
        "install(TARGETS exploration_node",
        extra + "\ninstall(TARGETS task_recovery_probe search_racer exploration_node",
    )
    cm = cm.replace(
        "ament_target_dependencies(runtime_probe rclcpp std_msgs)",
        "ament_target_dependencies(runtime_probe rclcpp std_msgs racer_interfaces "
        "nav_msgs sensor_msgs geometry_msgs visualization_msgs)",
    )

    fsm = " src/exploration_manager/fast_exploration_fsm.cpp"
    probes = (
        (args.map_probe, "hm3d", "native_map_probe", "hm3d_map_probe", ""),
        (
            args.execution_safety,
            "flight/overlays",
            "native_authorization_recovery_probe",
            "task_authorization_recovery_probe",
            fsm,
        ),
        (
            args.execution_safety,
            "flight/overlays",
            "native_review_continuation_probe",
            "task_review_continuation_probe",
            fsm,
        ),
    )
    for enabled, folder, source, target, companion in probes:
        if not enabled:
            continue
        filename = target + ".cpp" if folder.startswith("flight") else source + ".cpp"
        shutil.copyfile(ROOT / "tools" / folder / (source + ".cpp"), core / filename)
        cm = cm.replace(
            "ament_package()",
            f"""add_executable({target} {filename}{companion})
target_link_libraries({target} racer_algorithms)
ament_target_dependencies({target} rclcpp racer_interfaces std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs cv_bridge message_filters pcl_conversions ament_index_cpp)
install(TARGETS {target} DESTINATION lib/${{PROJECT_NAME}})
ament_package()""",
        )
    (core / "CMakeLists.txt").write_text(cm)

    for name, target in (
        ("runtime.hpp", "include/racer_ros2/runtime.hpp"),
        ("runtime_probe.cpp", "runtime_probe.cpp"),
    ):
        shutil.copyfile(ROOT / "tools/search/compat" / name, core / target)


def apply_overlays(core, args, consistent_inflation):
    frontier = core / "src/active_perception/frontier_finder.cpp"
    frontier.write_text(
        replace_once(
            frontier.read_text(),
            "auto vectors = es.eigenvectors().real();",
            "Eigen::Matrix2d vectors = es.eigenvectors().real();",
        )
    )
    manager = core / "src/exploration_manager/fast_exploration_manager.cpp"
    anchor = "  shortenPath(ed_->path_next_goal_);"
    manager.write_text(
        replace_once(
            manager.read_text(),
            anchor,
            anchor
            + '\n  if (ed_->path_next_goal_.size() < 3) { ROS_WARN("Degenerate viewpoint path"); return FAIL; }',
        )
    )

    # The overlays modify the same pinned sources in this exact order.
    # fsm_overlay and review_continuation_overlay provide anchors and headers
    # required by bearing_overlay and target_registry_overlay.
    sequence = (
        ("flight.overlays.fsm_overlay", True),
        ("flight.overlays.recovery_overlay", True),
        ("flight.overlays.return_overlay", True),
        ("flight.overlays.dynamics_overlay", True),
        ("hm3d.frontier_diagnostics", True),
        ("hm3d.vertical_sampling", True),
        ("hm3d.inflation_overlay", consistent_inflation),
        ("flight.overlays.safety_map_overlay", args.execution_safety),
        ("flight.overlays.optimizer_overlay", True),
        ("flight.overlays.authorization_recovery_overlay", args.execution_safety),
        ("flight.overlays.review_continuation_overlay", True),
        ("flight.overlays.bearing_overlay", True),
        ("flight.overlays.target_registry_overlay", True),
        ("flight.overlays.static_replan_overlay", args.execution_safety),
        ("flight.overlays.static_cancellation_overlay", args.execution_safety),
        ("flight.overlays.static_c2_overlay", args.execution_safety),
        ("flight.overlays.static_c2_boundary_overlay", args.execution_safety),
        ("flight.overlays.known_transit_overlay", args.execution_safety),
        ("flight.overlays.frontier_steps_overlay", args.execution_safety),
        ("flight.overlays.return_spline_overlay", args.execution_safety),
        ("flight.overlays.collision_stop_overlay", args.execution_safety),
        ("flight.overlays.fresh_review_overlay", args.execution_safety),
    )
    for module, enabled in sequence:
        if enabled:
            import_module("tools." + module).apply(core)


def write_manifest(output, args, consistent_inflation, migration_sha256):
    manifest = {
        "execution_safety": args.execution_safety,
        "diagnostic_map_probe": args.map_probe,
        "consistent_inflation": consistent_inflation,
        "base_migration_sha256": migration_sha256,
        "changes": [
            "opt-in static-event preview/replan/publication checks in execution-safety builds "
            "(default off; original stop-and-plan retained)",
            "opt-in bounded same-request review continuation with correlated actual arrival "
            "and deferred cancellation (default off)",
            "native viewpoint rejection diagnostics and opt-in bounded altitude sampling (default off)",
            "single-machine stop-and-plan driver",
            "constant-yaw normalization and fail-closed optimizer proposal transaction",
            "opt-in bounded native no-path recovery and Astar diagnostics",
            "opt-in native hard-rest boundaries and bounded common time feasibility",
            "opt-in guarded flight review/frontier recovery and stop-and-plan FSM",
            "reuse latest original-project ROS2 runtime shutdown fixes and probe",
            "own Eigen frontier eigenvectors temporary",
            "reject degenerate viewpoint path",
        ],
        "files": {
            str(f.relative_to(output)): hashlib.sha256(f.read_bytes()).hexdigest()
            for f in (output / "src").rglob("*")
            if f.is_file()
        },
    }
    (output / "task-overlay.json").write_text(json.dumps(manifest, indent=2) + "\n")


def main():
    args = parse_args()
    if args.output.resolve().is_relative_to(ROOT):
        raise ValueError("Build must be outside the source tree")
    base = ROOT / "external/racer_ros2_ws"
    _, migration_sha256 = verified_migration(base)
    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        raise FileExistsError(f"Build directory is not empty: {args.output}")
    shutil.copytree(base / "src", args.output / "src")
    core = args.output / "src/racer_core"
    configure_cmake(core, args)
    # A guarded trajectory relies on every nearby occupied cell contributing its inflation.
    consistent_inflation = args.execution_safety or args.consistent_inflation
    apply_overlays(core, args, consistent_inflation)
    write_manifest(args.output, args, consistent_inflation, migration_sha256)
    print(args.output)


if __name__ == "__main__":
    main()
