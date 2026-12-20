"""Translate the pinned RACER configuration to native ROS2 parameters/remaps."""
import ast
import math
import operator
import os
from pathlib import Path
import yaml

from aspire_planning.static_pair import (
    _static_feature_configuration,
    static_event_parameters,
    static_feature_options,
)
from tools.research.frontier_baselines.replay import launch_nodes

__all__ = [
    "configuration",
    "native_launch_nodes",
    "native_node_command",
    "scalar",
    "static_event_parameters",
    "static_feature_options",
]


def scalar(value, kind, limits):
    if value.startswith("$(eval ") and value.endswith(")"):
        expression = value[7:-1]
        for key, val in [("max_vel", limits["speed"]), ("max_acc", limits["acceleration"])]:
            expression = expression.replace("arg('" + key + "')", repr(val))
        ops = {
            ast.Add: operator.add,
            ast.Sub: operator.sub,
            ast.Mult: operator.mul,
            ast.Div: operator.truediv,
        }

        def evaluate(n):
            if isinstance(n, ast.Constant) and type(n.value) in (int, float):
                return n.value
            if isinstance(n, ast.BinOp) and type(n.op) in ops:
                return ops[type(n.op)](evaluate(n.left), evaluate(n.right))
            if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.USub):
                return -evaluate(n.operand)
            raise ValueError("Unsupported RACER parameter expression")

        value = str(evaluate(ast.parse(expression, mode="eval").body))
    if "$(" in value:
        raise ValueError("Unresolved RACER substitution: " + value)
    if kind == "auto":
        parsed = yaml.safe_load(value)
        if type(parsed) not in (str, int, float, bool):
            raise ValueError("Unsupported parameter scalar")
        if isinstance(parsed, float) and not math.isfinite(parsed):
            raise ValueError("Nonfinite parameter")
        return parsed
    if kind == "bool":
        if value.lower() not in ("true", "false"):
            raise ValueError("Invalid boolean")
        return value.lower() == "true"
    if kind == "int":
        return int(value)
    if kind == "double":
        result = float(value)
        if not math.isfinite(result):
            raise ValueError("Nonfinite parameter")
        return result
    return value


def native_launch_nodes(output, bounds, intrinsics, limits, template, fleet_size, **geometry):
    for node in launch_nodes(
        bounds, intrinsics, Path(output), template, limits, fleet_size, **geometry
    ):
        parameters = {"use_sim_time": True}
        parameters.update({
            p.get("name").replace("/", "."): scalar(p.get("value"), p.get("type", "auto"), limits)
            for p in node.findall("param")
        })
        executable = node.get("type")
        if executable == "exploration_node":
            # The ROS1 XML labels this count double; C++ consumes an integer.
            parameters["exploration.drone_num"] = int(parameters["exploration.drone_num"])
            parameters["exploration.init_plan_num"] = 0 if fleet_size == 1 else 2
        yield dict(
            name=node.get("name"),
            executable=executable,
            parameters=parameters,
            remappings=[(r.get("from"), r.get("to")) for r in node.findall("remap")],
        )


def native_node_command(spec, output, executables):
    name = spec["name"]
    path = output / (name + ".yaml")
    path.write_text(yaml.safe_dump({name: {"ros__parameters": spec["parameters"]}}))
    args = [
        str(executables / spec["executable"]),
        "--ros-args",
        "-r",
        "__node:=" + name,
        "--params-file",
        str(path),
    ]
    for source, target in spec["remappings"]:
        args.extend(["-r", source + ":=" + target])
    return args


def configuration(hello, output, template):
    hello, event_parameters = _static_feature_configuration(hello)
    fleet_size = len(hello["starts"])
    execution_limits = dict(speed=0.6, acceleration=0.8, jerk=2.0, yaw_rate=0.65)
    execution_limits.update(hello.get("motion_limits", {}))
    # Upstream uses per-axis translation bounds and soft yaw waypoint costs.
    # Leave margin inside the executor's norm/peak-rate limits; never weaken
    # execution validation or retime/refit the published native curve.
    if hello.get("planning_limits") is not None:
        supplied = hello["planning_limits"]
        if set(supplied) != set(execution_limits) or any(
            not math.isfinite(v) or not 0 < v <= execution_limits[k]
            for k, v in supplied.items()
        ):
            raise ValueError("Invalid explicit planner envelope")
        limits = dict(supplied)
    else:
        scale = hello.get("planning_scale", 0.85)
        if type(scale) not in (int, float) or not 0 < scale <= 1:
            raise ValueError("Native planning scale must be in (0,1]")
        limits = {
            key: value * (scale if key in ("speed", "acceleration", "yaw_rate") else 1.0)
            for key, value in execution_limits.items()
        }
    nodes = list(
        native_launch_nodes(
            output,
            hello["bounds"],
            hello["intrinsics"],
            limits,
            template,
            fleet_size,
            voxel_resolution=hello.get("voxel_resolution", 0.3),
            body_clearance=hello.get("body_clearance", 0.6),
        )
    )
    box_min_z, box_max_z = float(hello["flight_limits"][0]), float(hello["flight_limits"][1])
    if hello.get("execution_safety") is True:
        profile = hello.get("execution_safety_profile") or os.environ.get(
            "ASPIRE_EXECUTION_SAFETY_PROFILE"
        )
        margin_z = 0.03 if profile == "sitl_frontier" else 0.25
        starts_z = [float(s[2]) for s in hello["starts"]]
        if (
            box_min_z + margin_z < min(starts_z)
            and max(starts_z) < box_max_z - margin_z
            and box_max_z - box_min_z > 2.0 * margin_z + 0.2
        ):
            box_min_z += margin_z
            box_max_z -= margin_z
    for node in nodes:
        if node["executable"] == "exploration_node":
            params = node["parameters"]
            i = int(params["exploration.drone_id"]) - 1
            params.update({
                **event_parameters,
                "frontier.task_vertical_samples": bool(hello.get("vertical_samples", False)),
                "search.no_path_recovery": bool(hello.get("no_path_recovery", False)),
                "search.stop_and_plan": bool(hello.get("stop_and_plan", False)),
                "search.active_review": bool(hello.get("active_review", False)),
                "search.target_registry": hello.get("confirmation_mode") == "registry",
                "search.bearing_bias": bool(hello.get("bearing_bias", False)),
                "search.review_continuation": bool(hello.get("review_continuation", False)),
                "search.review_max_segments": int(hello.get("review_max_segments", 3)),
                "search.review_max_duration_s": float(hello.get("review_max_duration_s", 60.0)),
                "search.review_max_path_m": float(hello.get("review_max_path_m", 6.0)),
                "search.review_observation_hold_s": float(hello.get("review_observation_hold_s", 5.0)),
                "search.recover_frontiers": bool(
                    hello.get("recover_frontiers", hello.get("active_review", False))
                ),
                "fsm.authorized_execution": True,
                "fsm.replan_time": 1.5,
                "manager.min_time": bool(hello.get("min_time", True)),
                "search.hard_rest_boundary": bool(hello.get("feasible_time", False)),
                "search.feasible_time": bool(hello.get("feasible_time", False)),
                **{"search.executor_" + k: float(v) for k, v in hello.get("motion_limits", {}).items()},
                "manager.max_jerk": limits["jerk"],
                "manager.max_yawdot": limits["yaw_rate"],
                "bspline.limit_ratio": 1.0,
                "sdf_map.box_min_z": box_min_z,
                "sdf_map.box_max_z": box_max_z,
            })
            node["remappings"] += [
                ("/planning/execution_feedback", f"/baseline/feedback_{i}"),
                ("/planning/proposal_boundary", f"/baseline/boundary_{i}"),
            ]
    return nodes
