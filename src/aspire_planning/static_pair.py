"""Prepare and verify paired runtime settings without starting a simulator."""
import copy
import math
from sys import float_info

from aspire_interfaces.provenance import protocol_digest as digest
from aspire_interfaces.visibility import visibility_ros_arguments

STATIC_SETTING_KEYS = frozenset({
    "static_event_min_interval_s",
    "static_guidance_budget",
    "static_weak_enabled",
    "static_weak_trajectory_s",
    "static_weak_extra_cost",
    "static_weak_extra_path_m",
    "static_visibility_config",
    "static_visibility_model_id",
    "static_cancel_enabled",
    "static_review_policy",
    "static_moving_c2",
    "static_c2_lead_s",
})
ARM_SWITCHES = frozenset({"bearing_bias", "static_event_replan"})


def static_event_parameters(hello):
    enabled = hello.get("static_event_replan", False)
    audit = hello.get("static_event_audit", False)
    interval = hello.get("static_event_min_interval_s", -1.0)
    if type(enabled) is not bool or type(audit) is not bool:
        raise ValueError("Static event switches must be booleans")
    if type(interval) not in (int, float) or not math.isfinite(interval):
        raise ValueError("Static event interval must be finite")
    if audit and hello.get("confirmation_mode") != "registry":
        raise ValueError("Static event audit requires native registry")
    if enabled and (
        not audit
        or hello.get("stop_and_plan") is not True
        or hello.get("bearing_bias") is not True
        or hello.get("execution_safety") is not True
        or len(hello["starts"]) != 1
        or interval <= 0
    ):
        raise ValueError(
            "Static events require single-aircraft safety, stop-and-plan, "
            "registry audit, bearing policy and explicit interval"
        )
    weak = hello.get("static_weak_enabled", False)
    if type(weak) is not bool:
        raise ValueError("Static weak switch must be boolean")
    weak_limits = {}
    for name in ("static_weak_trajectory_s", "static_weak_extra_cost", "static_weak_extra_path_m"):
        value = hello.get(name, -1.0)
        usable = type(value) in (int, float) and -float_info.max <= value <= float_info.max
        if enabled and weak and (not usable or value <= 0):
            raise ValueError("Single-frame evidence requires explicit low-cost limits")
        weak_limits["search." + name] = float(value) if usable else -1.0
    budget = hello.get("static_guidance_budget") or {}
    if not isinstance(budget, dict):
        raise ValueError("Static mission envelope must be an object")
    numeric = (
        "duration_s",
        "reserve_time_s",
        "observation_s",
        "initial_energy_j",
        "reserve_energy_j",
        "power_upper_w",
    )
    if enabled:
        if (
            set(budget) != set(numeric) | {"model_id"}
            or not isinstance(budget["model_id"], str)
            or not 0 < len(budget["model_id"]) <= 128
        ):
            raise ValueError("Explicit static mission time/energy envelope and model identity required")
        if any(
            type(budget[k]) not in (float, int) or not math.isfinite(budget[k]) or budget[k] < 0
            for k in numeric
        ):
            raise ValueError("Invalid static budget units or limits")
        if (
            budget["duration_s"] <= budget["reserve_time_s"]
            or budget["initial_energy_j"] <= budget["reserve_energy_j"]
            or budget["power_upper_w"] <= 0
        ):
            raise ValueError("Static budget must preserve reserves")
    extra = {("search.static_budget." + k): float(budget.get(k, -1.0)) for k in numeric}
    extra["search.static_budget.model_id"] = str(budget.get("model_id", ""))
    session = hello.get("static_cancel_session", "")
    if not isinstance(session, str) or (
        session and (not session.isdecimal() or not 0 < int(session) < 2**53)
    ):
        raise ValueError("Invalid static cancellation session")
    moving = hello.get("static_moving_c2", False)
    lead = hello.get("static_c2_lead_s", -1.0)
    if lead is None and moving is False:
        lead = -1.0
    if type(moving) is not bool or type(lead) not in (int, float) or not math.isfinite(lead):
        raise ValueError("Invalid moving C2 switch or lead")
    if moving and (
        len(hello.get("starts", [])) != 1
        or hello.get("confirmation_mode") != "registry"
        or hello.get("static_cancel_enabled") is not True
        or lead <= 0
        or hello.get("execution_safety") is not True
        or hello.get("stop_and_plan") is not True
    ):
        raise ValueError(
            "Moving C2 requires explicit cancellation, safety, fallback stop-and-plan and positive lead"
        )
    if moving and hello.get("min_time", True) is not False:
        raise ValueError("Moving C2 requires explicit min_time=false for fixed-knot boundary constraints")
    policy = hello.get("static_review_policy", "legacy")
    if policy not in ("legacy", "unlimited", "fixed", "bounded"):
        raise ValueError("Unknown static review policy")
    if policy != "legacy" and (moving or hello.get("static_cancel_enabled")):
        raise ValueError("Review ablations use stopped execution without cancellation")
    return {
        "search.static_review_policy": policy,
        **extra,
        **weak_limits,
        "search.static_moving_c2": moving,
        "search.static_c2_lead_s": float(lead),
        "search.static_cancel_session": session,
        "search.static_weak_enabled": weak,
        "search.static_event_replan": enabled,
        "search.static_event_audit": audit,
        "search.static_event_min_interval_s": float(interval),
    }


def _static_feature_configuration(config):
    options = dict(config)
    starts = options.get("starts", options.get("fleet_starts", []))
    single_safety = options.get("execution_safety") is True and len(starts) == 1
    options["starts"] = starts
    if single_safety:
        options["stop_and_plan"] = True
    registry = options.get("confirmation_mode") == "registry"
    session = options.get("static_cancel_session", "")
    cancel = (
        single_safety
        and options.get("static_cancel_enabled") is True
        and isinstance(session, str)
        and 0 < len(session) <= 16
        and session.isdecimal()
        and 0 < int(session) < 2**53
    )
    options["static_cancel_session"] = session if cancel else ""
    options["static_cancel_enabled"] = cancel
    options["min_time"] = options.get("min_time", options.get("racer_min_time", True))
    lead = options.get("static_c2_lead_s", -1.0)
    moving = (
        cancel
        and registry
        and options.get("static_moving_c2") is True
        and options["min_time"] is False
        and type(lead) in (int, float)
        and math.isfinite(lead)
        and lead > 0
    )
    options["static_moving_c2"] = moving
    options["static_c2_lead_s"] = lead if moving else -1.0
    options["static_event_audit"] = registry and options.get("static_event_audit") is True
    options["static_event_replan"] = single_safety and options.get("static_event_replan") is True
    try:
        parameters = static_event_parameters(options)
    except (TypeError, ValueError, OverflowError):
        options.update(
            static_event_replan=False,
            static_event_min_interval_s=-1.0,
            static_guidance_budget={},
            static_weak_enabled=False,
            static_weak_trajectory_s=-1.0,
            static_weak_extra_cost=-1.0,
            static_weak_extra_path_m=-1.0,
        )
        parameters = static_event_parameters(options)
    return options, parameters


def static_feature_options(config):
    """Select compatible optional static features for the live runtime."""
    return _static_feature_configuration(config)[0]


def common_runtime_digest(runtime):
    excluded = ARM_SWITCHES | {"static_pair"}
    return digest({k: v for k, v in runtime.items() if k not in excluded})


def apply_static_settings(runtime, settings, *, guided, seconds=None, budget_clock=None):
    """Both arms share every setting except the two guidance switches.

    Values must be supplied explicitly from validation. This function does not
    decide that they are calibrated or authorize any experiment.
    """
    if not isinstance(runtime, dict) or not isinstance(settings, dict) or type(guided) is not bool:
        raise ValueError("Runtime/settings objects and boolean arm required")
    unknown = settings.keys() - STATIC_SETTING_KEYS
    if unknown:
        raise ValueError("Unknown static setting: " + ",".join(sorted(map(str, unknown))))
    result = copy.deepcopy(runtime)
    result.pop("static_pair", None)
    result.update(copy.deepcopy(settings))
    if "static_cancel_enabled" in result:
        result["static_cancel_enabled"] = result["static_cancel_enabled"] is True
    result.update(static_event_audit=True, bearing_bias=guided, static_event_replan=guided)
    aliases = [result[key] for key in ("fleet_starts", "search_starts", "starts") if key in result]
    starts = aliases[0] if aliases else None
    if any(value != starts for value in aliases[1:]):
        raise ValueError("Conflicting static fleet start fields")
    min_time = result.get("racer_min_time", result.get("min_time", True))
    if "min_time" in result and result["min_time"] != min_time:
        raise ValueError("Conflicting static timing fields")
    if not isinstance(starts, list):
        raise ValueError("Static paired runtime requires a fleet start list")
    # Keep the validated aliases aligned with the actual NativeLeaseAgent input.
    result["fleet_starts"] = copy.deepcopy(starts)
    result["racer_min_time"] = min_time
    # Validate treatment requirements even while generating baseline. Incomplete
    # settings must not pass unnoticed merely because that arm disables guidance.
    static_event_parameters(
        dict(result, starts=starts, min_time=min_time, bearing_bias=True, static_event_replan=True)
    )
    visibility_ros_arguments(result)
    duration = result["static_guidance_budget"]["duration_s"]
    if seconds is not None and (type(seconds) not in (int, float) or seconds != duration):
        raise ValueError("Harness time budget must equal the declared mission duration")
    if budget_clock is not None and budget_clock != "sim":
        raise ValueError("Paired static searches require the same simulation-time budget")
    result["static_pair"] = dict(
        arm="guided" if guided else "baseline",
        common_runtime_sha256=common_runtime_digest(result),
    )
    return result


def prepare_pair(runtime, settings):
    baseline = apply_static_settings(runtime, settings, guided=False)
    guided = copy.deepcopy(baseline)
    guided.update(dict.fromkeys(ARM_SWITCHES, True))
    guided["static_pair"]["arm"] = "guided"
    return dict(baseline=baseline, guided=guided)
