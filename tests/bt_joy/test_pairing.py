"""The pairing agent's gates: the window, HID-only, the policy its launch waits for, and the reply the app parses."""

from __future__ import annotations

import contextlib
import json
import re
from pathlib import Path

import pytest
from husky_bt_joy.pairing import (
    BT_JOY_DEV,
    HID_UUID,
    JOY_NODE,
    TELEOP_NODE,
    pairing_allowed,
    pairing_reply,
    phone_teleop_params,
    service_allowed,
    start_all,
)


def test_pairing_only_inside_the_window():
    assert pairing_allowed(now_s=100.0, window_end_s=160.0)
    assert not pairing_allowed(now_s=160.0, window_end_s=160.0)
    # No window was ever opened: the end is at zero on the monotonic clock.
    assert not pairing_allowed(now_s=5.0, window_end_s=0.0)


@pytest.mark.parametrize(
    ("uuid", "paired", "allowed"),
    [
        (HID_UUID, True, True),
        (HID_UUID.upper(), True, True),
        (HID_UUID, False, False),
        ("0000110b-0000-1000-8000-00805f9b34fb", True, False),  # A2DP sink
        ("00001105-0000-1000-8000-00805f9b34fb", True, False),  # OBEX object push
    ],
)
def test_only_hid_from_a_paired_device(uuid, paired, allowed):
    assert service_allowed(uuid, paired) is allowed


def test_reply_carries_the_address_the_app_bonds_to():
    reply = json.loads(pairing_reply("AA:BB:CC:DD:EE:FF", "cpr-a200-0553", 60.0))
    assert reply == {"address": "AA:BB:CC:DD:EE:FF", "name": "cpr-a200-0553", "window_s": 60.0}


def test_the_phone_teleop_takes_the_generated_parameters_on_its_own_device():
    generated = {
        "a200_0553": {
            "teleop_twist_joy_node": {"ros__parameters": {"enable_button": 4, "scale_linear.x": 0.4}},
            "joy_node": {"ros__parameters": {"deadzone": 0.1, "autorepeat_rate": 20.0, "dev": "/dev/input/js0"}},
        }
    }
    params = phone_teleop_params(generated)["a200_0553"]
    assert params[JOY_NODE]["ros__parameters"] == {"deadzone": 0.1, "autorepeat_rate": 20.0, "dev": BT_JOY_DEV}
    assert params[TELEOP_NODE]["ros__parameters"] == {"enable_button": 4, "scale_linear.x": 0.4}
    # The generated file stays untouched: Clearpath's joy_node keeps reading js0.
    assert generated["a200_0553"]["joy_node"]["ros__parameters"]["dev"] == "/dev/input/js0"


def test_the_launch_gates_on_the_policy_the_installer_writes():
    """The launch starts the agent only where the installer's D-Bus policy is; a path the two disagree on would turn
    the pairing off on every robot, without an error."""
    repo = Path(__file__).resolve().parents[2]
    launch = (repo / "src/husky_bt_joy/launch/bt_joy.launch.py").read_text(encoding="utf-8")
    installer = (repo / "setup/install-clearpath-custom-setup.sh").read_text(encoding="utf-8")
    (gate,) = re.findall(r'^DBUS_POLICY = Path\("([^"]+)"\)$', launch, re.MULTILINE)
    (written,) = re.findall(r'^BT_JOY_DBUS_POLICY="([^"]+)"$', installer, re.MULTILINE)
    assert gate == written


def test_a_failed_second_start_stops_the_first_child():
    stopped = []

    class Child:
        def __init__(self, command):
            if command == "teleop":
                raise OSError("no such executable")
            self.command = command

        def terminate(self):
            stopped.append(self.command)

        def wait(self, timeout):
            return 0

    with pytest.raises(OSError), contextlib.ExitStack() as resources:
        start_all(Child, ["joy", "teleop"], resources)
    assert stopped == ["joy"]
