"""Render existing Clearpath @NAME@ files before Ansible changes the target."""

import json
import re
import subprocess
from ipaddress import IPv4Address
from pathlib import Path

import yaml

TOKEN = re.compile(r"@([A-Z_][A-Z_0-9]*)@")
BIN = "/usr/local/bin/"
SYSTEMD = "/etc/systemd/system/"
WRAPPERS = {
    "JS_WRAPPER": "joint-states.sh",
    "MD_WRAPPER": "manipulator-diagnostics.sh",
    "NAV_WRAPPER": "navigation.sh",
    "RG6_BRIDGE_WRAPPER": "rg6-grip-bridge-wrapper",
    "UR_DASH_WRAPPER": "ur-dashboard.sh",
    "USM_WRAPPER": "ur-state-manager.sh",
}
SCRIPTS = {
    "boot_patches.py": "clearpath-custom-setup.py",
    "manipulators_watchdog.sh": "manipulators-watchdog.sh",
    "patch_physics.py": "physics-patch",
    "patch_platform_visuals.py": "platform-visuals-patch",
    "patch_realsense.py": "realsense-patch",
    "patch_ride_height.py": "ride-height-patch",
}
RG6 = {
    "rg6_control/scripts/rg6_grip_bridge.py": "rg6-grip-bridge",
    "rg6_control/scripts/rg6_moveit_patch.py": "rg6-moveit-patch",
    "rg6_control/scripts/rg6_finger_kinematics.json": "rg6_finger_kinematics.json",
    "rg6_description/config/rg6_v2.yaml": "rg6_v2.yaml",
}


def variables(config):
    system = config["system"]
    user, namespace = system["username"], system["ros2"]["namespace"]
    if not re.fullmatch(r"[a-z_][a-z0-9_-]*", user) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", namespace):
        raise ValueError("Invalid system user or ROS namespace")
    arm = config["manipulators"]["arms"][0]
    return {
        "REAL_USER": user,
        "USER_HOME": "/home/" + user,
        "ROBOT_NS": namespace,
        "MANIP_NS": "/" + namespace + "/manipulators",
        "ARM_ROBOT_IP": str(IPv4Address(arm["robot_ip"])),
        "NAV_MAP": "labor.yaml",
        "PY_PATH": BIN + SCRIPTS["boot_patches.py"],
        "WD_BIN": BIN + SCRIPTS["manipulators_watchdog.sh"],
        "RG6_BRIDGE_BIN": BIN + RG6["rg6_control/scripts/rg6_grip_bridge.py"],
        **{key: BIN + name for key, name in WRAPPERS.items()},
    }


def manifest(setup_dir, tools_dir=None):
    """Build the whole plan before the first copy. Missing sources and unknown tokens are fatal."""
    setup = Path(setup_dir)
    values = variables(yaml.safe_load((setup / "config/robot.yaml").read_text()))
    files = {}

    def add(source, destination, mode, template=False):
        if destination in files:
            raise ValueError(f"Duplicate destination {destination}")
        text = source.read_text()
        if template:
            text = TOKEN.sub(lambda match: values[match[1]], text)
        if source.suffix == ".py":
            compile(text, str(source), "exec")
        elif mode == "0755":
            subprocess.run(["bash", "-n"], input=text, text=True, check=True)
        elif source.suffix == ".json":
            json.loads(text)
        elif source.suffix == ".yaml":
            yaml.safe_load(text)
        files[destination] = dict(dest=destination, mode=mode, content=text)

    for name, target in SCRIPTS.items():
        add(setup / "scripts" / name, BIN + target, "0755")
    if tools_dir:
        for name, target in RG6.items():
            add(Path(tools_dir) / "src" / name, BIN + target, "0755" if name.endswith(".py") else "0644")
    templates = setup / "systemd"
    for name in WRAPPERS.values():
        add(templates / (name + ".in"), BIN + name, "0755", True)
    add(
        templates / "clearpath-custom-navigation.sudoers.in", "/etc/sudoers.d/clearpath-custom-navigation", "0440", True
    )
    for name in (
        "clearpath-custom-setup.service",
        "clearpath-custom-joint-states.service",
        "clearpath-custom-manipulator-diagnostics.service",
        "clearpath-custom-manipulators-watchdog.service",
        "clearpath-custom-manipulators-watchdog.timer",
        "clearpath-custom-navigation@.service",
        "clearpath-custom-rg6-grip-bridge.service",
        "clearpath-custom-ur-dashboard.service",
        "clearpath-custom-ur-state-manager.service",
        "clearpath-manipulators.service.d/override.conf",
        "clearpath-platform-extras.service.d/override.conf",
        "clearpath-platform.service.d/override.conf",
    ):
        add(templates / (name + ".in"), SYSTEMD + name, "0644", True)
    return list(files.values())


def validate_profile(selected):
    """Treat a missing optional group differently from a broken installation."""
    paths = {entry["dest"] for entry in selected}
    base = {BIN + name for name in SCRIPTS.values()} - {BIN + SCRIPTS["manipulators_watchdog.sh"]}
    base.update(
        {
            BIN + WRAPPERS["JS_WRAPPER"],
            SYSTEMD + "clearpath-custom-setup.service",
            SYSTEMD + "clearpath-custom-joint-states.service",
        }
    )
    groups = {
        "ur-dashboard": ["ur-dashboard.sh"],
        "ur-state-manager": ["ur-state-manager.sh"],
        "navigation@": ["navigation.sh", "/etc/sudoers.d/clearpath-custom-navigation"],
        "manipulator-diagnostics": ["manipulator-diagnostics.sh"],
        "manipulators-watchdog": [
            "manipulators-watchdog.sh",
            SYSTEMD + "clearpath-custom-manipulators-watchdog.timer",
            SYSTEMD + "clearpath-manipulators.service.d/override.conf",
        ],
        "rg6-grip-bridge": ["rg6-grip-bridge-wrapper", "rg6-grip-bridge", "rg6_finger_kinematics.json"],
    }
    for unit, names in groups.items():
        group = {SYSTEMD + "clearpath-custom-" + unit + ".service"}
        group.update(name if name.startswith("/") else BIN + name for name in names)
        if paths & group:
            base.update(group)
    if base - paths:
        raise ValueError(f"Incomplete installation, provision missing files first: {sorted(base - paths)}")
    return True


class FilterModule:
    def filters(self):
        return {"husky_manifest": manifest, "husky_complete": validate_profile}
