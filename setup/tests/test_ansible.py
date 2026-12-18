"""Keep the update playbook compatible with provisioning on the shipped A200."""

import importlib.util
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

SETUP = Path(__file__).resolve().parents[1]
ANSIBLE = SETUP / "ansible"
SPEC = importlib.util.spec_from_file_location("husky_manifest", ANSIBLE / "filter_plugins/husky.py")
plugin = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(plugin)


def test_playbooks_parse():
    for path in ANSIBLE.rglob("*.yml"):
        assert isinstance(yaml.safe_load(path.read_text()), list)


def test_shipping_profile_matches_bash(tmp_path):
    installer = (SETUP / "install-clearpath-custom-setup.sh").read_text()
    config = installer[installer.index('HUSKY_REPO_URL="') : installer.index("# --- arguments")]
    renderer = installer[installer.index("render_template() {") : installer.index("install_template() {")]
    entries = re.findall(r'"\$\{(\w+)\}\|((?:systemd|scripts)/[^"]+)"', installer)
    assert len(entries) == 25
    expected = {}
    for key, source in entries:
        script = "REAL_USER=robot\nUSER_HOME=/home/robot\n" + config + renderer
        script += f"\nread_robot_values {SETUP / 'config/robot.yaml'}\n" + f'printf "%s\\n" "${key}"\n'
        script += 'render_template "$1"' if source.endswith(".in") else 'cat "$1"'
        output = subprocess.check_output(["bash", "-ec", script, "_", str(SETUP / source)], cwd=tmp_path, text=True)
        dest, content = output.split("\n", 1)
        expected[dest] = content
    actual = {f["dest"]: f["content"] for f in plugin.manifest(SETUP)}
    assert actual == expected


def test_variables_come_from_robot_yaml():
    config = yaml.safe_load((SETUP / "config/robot.yaml").read_text())
    config["system"]["ros2"]["namespace"] = "other"
    config["manipulators"]["arms"][0]["robot_ip"] = "192.0.2.3"
    values = plugin.variables(config)
    assert values["MANIP_NS"] == "/other/manipulators"
    assert values["ARM_ROBOT_IP"] == "192.0.2.3"
    config["system"]["username"] = "bad user"
    with pytest.raises(ValueError):
        plugin.variables(config)


def test_the_bash_installer_reads_the_arm_and_namespace_from_robot_yaml(tmp_path):
    installer = (SETUP / "install-clearpath-custom-setup.sh").read_text()
    config = installer[installer.index('HUSKY_REPO_URL="') : installer.index("# --- arguments")]
    robot = yaml.safe_load((SETUP / "config/robot.yaml").read_text())
    robot["system"]["ros2"]["namespace"] = "other"
    robot["manipulators"]["arms"][0]["robot_ip"] = "192.0.2.3"
    (tmp_path / "robot.yaml").write_text(yaml.safe_dump(robot))
    script = f'{config}\nread_robot_values {tmp_path / "robot.yaml"}\nprintf \'%s %s\\n\' "$ARM_ROBOT_IP" "$MANIP_NS"'
    out = subprocess.check_output(["bash", "-ec", script], cwd=tmp_path, text=True)
    assert out.split() == ["192.0.2.3", "/other/manipulators"]
    assert "192.168.131.40" not in config, "the address is robot.yaml's alone"


def test_the_bash_installer_reads_robot_yaml_only_after_the_clone():
    """Fetched alone, the installer has no robot.yaml beside it: nothing may read one before the clone and pull."""
    installer = (SETUP / "install-clearpath-custom-setup.sh").read_text()
    calls = [m.start() for m in re.finditer(r"^\s*read_robot_values ", installer, re.MULTILINE)]
    clone = installer.index("# --- clone husky and tools")
    verify = installer.index('if [ "$DO_VERIFY" -eq 1 ]; then')
    assert len(calls) == 2 and verify < calls[0] < clone < calls[1]


def test_unresolved_token_fails_before_deployment(tmp_path):
    for directory in ("config", "scripts", "systemd"):
        shutil.copytree(SETUP / directory, tmp_path / directory)
    (tmp_path / "systemd/navigation.sh.in").write_text("@UNDEFINED@")
    with pytest.raises(KeyError, match="UNDEFINED"):
        plugin.manifest(tmp_path)


def test_tools_sources_required_and_validated(tmp_path):
    with pytest.raises(FileNotFoundError):
        plugin.manifest(SETUP, tmp_path)
    for name in plugin.RG6:
        source = tmp_path / "src" / name
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_text("pass" if name.endswith(".py") else "{}")
    files = plugin.manifest(SETUP, tmp_path)
    assert len(files) == 29
    assert len({f["dest"] for f in files}) == 29
    assert [f["dest"] for f in files if f["mode"] == "0440"] == ["/etc/sudoers.d/clearpath-custom-navigation"]
    (tmp_path / "src/rg6_control/scripts/rg6_grip_bridge.py").write_text("def broken(")
    with pytest.raises(SyntaxError):
        plugin.manifest(SETUP, tmp_path)


def test_optional_group_may_be_absent_but_never_partial():
    profile = plugin.manifest(SETUP)
    profile = [entry for entry in profile if "rg6-grip" not in entry["dest"]]
    assert plugin.validate_profile(profile)
    profile = [entry for entry in profile if not entry["dest"].endswith("ur-dashboard.sh")]
    with pytest.raises(ValueError, match="ur-dashboard.sh"):
        plugin.validate_profile(profile)
    assert plugin.validate_profile([entry for entry in profile if "ur-dashboard" not in entry["dest"]])
