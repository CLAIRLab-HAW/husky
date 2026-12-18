"""The RG6 side: the bridge's JSON state, whether the tool connector carries a signal at all, and the gripper's
verdict and summary.  ROS-free."""

import json

from .arm import arm_is_off, robot_mode_name, tool_supply_possible
from .values import age_text, flag, number, text
from .verdict import ERROR, OK, WARN, Verdict, inactive

#: Fields that ``rg6_grip_bridge.status_payload`` delivers, with the type they
#: must have.  What is missing becomes None -- a bridge that does not send a
#: field should empty only that row, not the whole panel.
BRIDGE_FIELDS = {
    "width_m": (int, float),
    "busy": bool,
    "grip_detected": bool,
    "status": int,
    "safety_failed": bool,
    "last_command": str,
}

#: The widths the RG6 can measure [m]: rg6_grip_bridge's ``WIDTH_RANGE_MM``.
WIDTH_RANGE_M = (0.0, 0.160)


def parse_bridge_state(data):
    """JSON from ``<ns>/rg6/bridge_state`` ─▶ dict, or None if unusable.

    Why it is parsed at all:  ``rg6_grip_bridge`` reports the gripper state as JSON inside a ``std_msgs/String``, not as
    a typed message.  In exchange the string costs the type check a .msg gets for free, so that check lives here.

    None of this may raise:  a callback that dies on a foreign payload takes the whole diagnostics node with it -- and
    then the statement about the ARM is missing too, which has nothing to do with the gripper.
    """
    try:
        raw = json.loads(data)
    except (TypeError, ValueError):
        return None
    if not isinstance(raw, dict):
        return None
    out = {}
    for name, want in BRIDGE_FIELDS.items():
        value = raw.get(name)
        if value is None:
            out[name] = None
        elif want is bool:
            out[name] = value if isinstance(value, bool) else None
        elif isinstance(value, bool):
            # In Python bool is an int subclass -- without this branch a "width_m": true would pass as a number.
            out[name] = None
        else:
            out[name] = value if isinstance(value, want) else None
    if out["width_m"] is None and raw.get("width_m") is not None:
        return None  # a width that is not a number: unusable
    return out


def bridge_measured(state):
    """Did the URCap MEASURE, or merely answer?  Mirrors ``Rg6State.readable`` in rg6_grip_bridge.

    Unpowered, the endpoint still answers, with its sentinels (status -1, width -999 mm); the bridge publishes them on
    purpose.  A state that lacks the status or the width says nothing either.
    """
    width_m, status = state["width_m"], state["status"]
    lo_m, hi_m = WIDTH_RANGE_M
    return status is not None and status >= 0 and width_m is not None and lo_m <= width_m <= hi_m


def gripper_signal_valid(ai2_v, ai3_v, dead_threshold):
    """Does the RG6 deliver a valid tool signal at all? ─▶ bool.

    The probe is the voltage against ``dead_input_threshold`` (0.2 V): with no 24 V tool supply present, AI2 (width) and
    AI3 (force) drop to ~0.05 V.

    Why the VOLTAGE and not the answer of the XML-RPC endpoint:  the endpoint sits in the control box and answers even
    when nothing is powered at the tool connector.  It knows what it commanded last -- AI2/AI3 know what the hardware
    does.
    """
    if ai2_v is None or ai3_v is None:
        return False
    return ai2_v >= dead_threshold or ai3_v >= dead_threshold


def gripper_level(state_age, timeout, signal_valid, robot_mode, ai2_v, dead_threshold):
    """Evaluation of the RG6 state ─▶ Verdict.

    The RG6 hangs off the UR tool connector: without a powered arm it cannot have any supply at all.  That is then not a
    gripper fault but a consequence of the arm state -- hence grey (arm deliberately off) or WARN (arm in a state in
    which it should be powered).
    """
    if state_age is None:
        return Verdict(ERROR, "no rg6/bridge_state - is rg6-grip-bridge running?")
    if state_age > timeout:
        # The bridge STAYS SILENT when the XML-RPC endpoint does not answer (it prefers reporting nothing over an old
        # value).  A status that is too old is therefore exactly the signal for "endpoint gone".
        return Verdict(
            ERROR, f"rg6/bridge_state silent for {state_age:.1f}s - rg6-grip-bridge dead or URCap endpoint gone?"
        )

    if not signal_valid:
        raw = "n/a" if ai2_v is None else f"{ai2_v:.2f} V"
        if arm_is_off(robot_mode):
            return inactive(f"arm switched off - gripper without supply (tool signal {raw})")
        if tool_supply_possible(robot_mode) is False:
            return Verdict(
                WARN,
                f"arm not powered ({robot_mode_name(robot_mode)}) - gripper without supply (tool signal {raw})",
            )
        # Arm powered, still no signal: the 24 V tool supply is not present. Switching it on is the business of the
        # OnRobot URCap -- the ROS route there would go over a tool DO, and the URCap occupies that itself.  No ROS
        # service can repair this; the place to look is the teach pendant.
        return Verdict(
            WARN,
            f"no valid tool signal ({raw} < "
            f"{dead_threshold:.2f} V) - tool unpowered: "
            "is the URCap program running on the pendant?",
        )
    return Verdict(OK, "ready")


def gripper_summary(width_m, grip_detected, busy, stroke_m):
    """Short text for the OK message: 'open, 158mm (99%)' / 'holding, 42mm'."""
    if width_m is None:
        return "width unknown"
    mm = width_m * 1000.0
    pct = 100.0 * width_m / stroke_m if stroke_m > 0.0 else 0.0
    if busy:
        state = "moving"
    elif grip_detected:
        state = "holding"
    elif width_m >= 0.95 * stroke_m:
        state = "open"
    elif width_m <= 0.02:
        state = "closed"
    else:
        state = "part open"
    return f"{state}, {mm:.0f}mm ({pct:.0f}%)"


def gripper_status(
    state, state_age, timeout, ai2_v, ai3_v, tool_voltage, robot_mode, stroke_m, dead_threshold, *, tool_age
):
    """The Gripper status ─▶ (Verdict, values).

    Two sources, deliberately kept apart.  The STATE (width, busy, grip_detected) comes from the bridge and thus from
    the device itself.  The VOLTAGES AI2/AI3 come from ``tool_data`` and answer whether there is any supply at the
    tool connector at all; merging them would make the AI2 curve, mis-calibrated by up to 17 mm (R19), a width source.

    :param state: the last :func:`parse_bridge_state` result, or None before the first.
    :param ai2_v: AI2 [V], None without ``tool_data``; ``ai3_v`` is AI3, ``tool_voltage`` the measured supply.
    :param tool_age: the age of that ``tool_data`` sample [s], None before the first; older than ``timeout``, the
        voltages count as absent.
    """
    if tool_age is None or not 0.0 <= tool_age <= timeout:
        ai2_v = ai3_v = tool_voltage = None
    # Validity rests on the analog signal alone: it is the only HARDWARE feedback about the tool supply.
    valid = gripper_signal_valid(ai2_v, ai3_v, dead_threshold)
    verdict = gripper_level(state_age, timeout, valid, robot_mode, ai2_v, dead_threshold)
    if state is None:
        return verdict, {"state_age_s": age_text(state_age), "ai2_v": number(ai2_v, ".3f")}

    measured = valid and bridge_measured(state)
    width = state["width_m"] if measured else None
    if verdict.level == OK and not verdict.inactive:
        if state["safety_failed"]:
            verdict = Verdict(ERROR, f"RG6 safety fault (device status {text(state['status'])})")
        elif state["safety_failed"] is None:
            verdict = Verdict(WARN, "the RG6 reports no safety state (safety_failed missing)")
        elif not measured:
            verdict = Verdict(WARN, f"the RG6 answers without a measurement (device status {text(state['status'])})")
        else:
            verdict = verdict._replace(message=gripper_summary(width, state["grip_detected"], state["busy"], stroke_m))
    return verdict, {
        "width_m": number(width, ".4f"),
        "width_mm": number(None if width is None else width * 1000.0, ".1f"),
        "width_percent": number(None if width is None or stroke_m <= 0.0 else 100.0 * width / stroke_m, ".0f"),
        "stroke_mm": f"{stroke_m * 1000.0:.0f}",
        # The raw values are the diagnosis itself, and a cross-check because they do NOT share the width's source.
        "ai2_v": number(ai2_v, ".3f"),
        "ai3_v": number(ai3_v, ".3f"),
        "signal_valid": flag(valid),
        "dead_input_threshold_v": f"{dead_threshold:.2f}",
        # Without tool voltage the device reports nothing trustworthy either.
        "grip_detected": flag(state["grip_detected"] if measured else None),
        "busy": flag(state["busy"] if measured else None),
        # Device status, straight from the endpoint (rg_get_status / rg_get_safety_failed).
        "device_status": text(state["status"]),
        "safety_failed": flag(state["safety_failed"]),
        "last_command": text(state["last_command"]),
        # REAL hardware feedback: the measured voltage, not a commanded setpoint.
        "tool_output_voltage_v": number(tool_voltage, ".0f"),
        "state_age_s": age_text(state_age),
    }
