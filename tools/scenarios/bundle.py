"""Compose a D-owned world with the flight profile and evaluation contact sensor."""
import argparse
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from tools.scenarios.room import DEFAULT_SPEC, build_room
from aspire_interfaces.envelope import TRACKING_MARGIN, VoxelConfig

PERFORMANCE_PROFILES = ("legacy", "moderate", "consistent", "bounded-fast")


def align_launch_bounds(bounds, start, grid):
    """Shift lower x/y bounds outward by < res when a wall skirts the hover edge."""
    aligned = [list(bounds[0]), list(bounds[1])]
    margin = TRACKING_MARGIN + grid.clearance
    res = grid.resolution
    for axis in (0, 1):
        lo, hi = aligned[0][axis], aligned[1][axis]
        pos = start[axis]
        if margin <= pos - lo < margin + res:
            hover_edge = pos - margin
            aligned[0][axis] = hover_edge - math.ceil((hover_edge - lo) / res) * res
        elif margin <= hi - pos < margin + res:
            hover_edge = pos + margin
            rem = (hover_edge - lo) % res
            if rem > 1e-9:
                aligned[0][axis] = lo - (res - rem)
    return aligned


def _bootstrap_altitudes(start_z, flight_limits):
    lo, hi = flight_limits
    safe_lo, safe_hi = lo + TRACKING_MARGIN, hi - TRACKING_MARGIN
    levels = []
    if start_z - safe_lo > 1e-6:
        low = round(max(safe_lo, start_z - 0.45), 6)
        if low < start_z - 1e-6:
            levels.append(low)
    if safe_hi - start_z > 1e-6:
        high = round(min(safe_hi, start_z + 0.45), 6)
        if high > start_z + 1e-6:
            levels.append(high)
    levels.append(float(start_z))
    return levels


def scene(out, negative, layout="original", performance="legacy", *, spec_path=DEFAULT_SPEC):
    if performance not in PERFORMANCE_PROFILES:
        raise ValueError(f"Unknown flight performance profile: {performance}")
    flight_limits = build_room(out, spec_path, layout, negative)
    base_path = out / "models/annual_base_0/model.sdf"
    tree = ET.parse(base_path)
    link = tree.find('model/link[@name="base_link"]')
    sensor = ET.SubElement(link, "sensor", name="evaluation_contact", type="contact")
    for tag, value in (
        ("always_on", "true"),
        ("update_rate", "20"),
        ("topic", "/evaluation/contacts"),
    ):
        ET.SubElement(sensor, tag).text = value
    contact = ET.SubElement(sensor, "contact")
    for collision in link.findall("collision"):
        ET.SubElement(contact, "collision").text = collision.get("name")
    tree.write(base_path)

    cfg = json.loads((out / "runtime.json").read_text())
    grid = VoxelConfig(**cfg.get("voxel_map", {}))
    start = cfg["fleet_starts"][0]
    cfg.update(
        research_planner="racer_ros2",
        native_frame_source="mapper_observation",
        bounds=align_launch_bounds(cfg["bounds"], start, grid),
        racer_planning_scale=0.85,
        racer_flight_limits=flight_limits,
        control_timing_diagnostics=True,
        bootstrap_altitudes=_bootstrap_altitudes(start[2], flight_limits),
        layout=layout,
        performance_profile=performance,
    )
    if performance != "legacy":
        cfg.update(
            motion_limits=dict(speed=1.0, acceleration=1.2, jerk=4.0, yaw_rate=0.9),
            racer_planning_limits=dict(speed=0.8, acceleration=0.95, jerk=4.0, yaw_rate=0.75),
            racer_min_time=performance != "consistent",
            racer_feasible_time=True,
        )
    if performance == "bounded-fast":
        cfg.update(
            motion_limits=dict(speed=1.2, acceleration=1.5, jerk=4.0, yaw_rate=1.0),
            racer_planning_limits=dict(speed=1.0, acceleration=1.2, jerk=4.0, yaw_rate=0.85),
            racer_min_time=False,
            racer_feasible_time=True,
        )
    (out / "runtime.json").write_text(json.dumps(cfg, indent=2))
    return cfg


def main():
    parser = argparse.ArgumentParser(
        description="Prepare an indoor search scene without starting flight."
    )
    parser.add_argument("--spec", type=Path, default=DEFAULT_SPEC)
    parser.add_argument("--layout", default="original")
    parser.add_argument("--negative", action="store_true")
    parser.add_argument("--performance", choices=PERFORMANCE_PROFILES, default="legacy")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.exists():
        parser.error(f"output already exists: {args.output}")
    with TemporaryDirectory(dir=args.output.parent) as staging:
        ready = Path(staging) / "scene"
        ready.mkdir()
        scene(ready, args.negative, args.layout, args.performance, spec_path=args.spec)
        (ready / "bundle.json").write_text(json.dumps({"version": 1, "negative": args.negative}))
        ready.rename(args.output)
    print(args.output)


if __name__ == "__main__":
    main()
