#!/usr/bin/env python3
"""boot_patches: the boot service's script; patches files after generation, before the sub-services read them.

It edits only what robot.yaml cannot express.  Each step with a patcher of its own calls the installer's root-owned
copy under /usr/local/bin; the patcher's header says why the step exists.  Step numbers are stable, so a reference
to one (the watchdog names step 3) keeps pointing at it.

  2. realsense-patch: the Realsense mesh URIs to package://, the D435's colored mesh and collision box
  3. move_arm_joint_states: the arm JSB onto manipulators/joint_states
  4. rg6-moveit-patch: the RG6 into the generated robot.srdf
  5. physics-patch: joint dynamics and inertials into the apt descriptions
  6. ride-height-patch: this vehicle's loaded wheel radius under base_footprint
  7. platform-visuals-patch: the wheels and the chassis as on the a200-0553

Steps 5 to 7 edit what the Clearpath generator reads and step 4 what it writes, so step 4 runs last.  Every edit is
idempotent, keeps a .bak and writes atomically; a missing file or key skips that change with a warning.
"""

import os
import re
import shutil
import sys

TAG = "clearpath-custom-setup"
#: rg6_description's model config, the root-owned copy the installer puts beside rg6-moveit-patch.
RG6_MODEL_CONFIG = "/usr/local/bin/rg6_v2.yaml"

#: The remap pair of the arm JSB in clearpath_manipulators/control.launch.py.  Anchored on the second token too:
#: 'platform','dynamic_joint_states' stands right next to it and must not be touched.
ARM_JS_RX = re.compile(r"([\'\"])platform\1(\s*,\s*)([\'\"])joint_states\3")
ARM_JS_SUB = r"\1manipulators\1\2\3joint_states\3"

# ---------------------------------------------------------------------------


def log(msg, err=False):
    """Log line (stdout/stderr); captured by journald via SyslogIdentifier."""
    print(f"{TAG}: {msg}", file=(sys.stderr if err else sys.stdout), flush=True)


def move_arm_joint_states(label):
    """Step 3: remap the arm JSB publisher from platform/joint_states to manipulators/joint_states.

    ``clearpath_manipulators/control.launch.py`` puts the arm's joint_states into the platform namespace.  The apt
    file is patched on every boot, since an update restores it; dynamic_joint_states stays on platform.  A relay
    (gripper_control ``joint_states.launch.py``) mirrors the arm's joint_states back onto platform for RSP and
    move_group.
    """
    import glob

    files = glob.glob("/opt/ros/*/share/clearpath_manipulators/launch/control.launch.py")
    rx = ARM_JS_RX
    changed = []
    for path in files:
        try:
            with open(path) as f:
                content = f.read()
        except OSError as e:
            # Skipped, so the run still reports the files it did reach; this one keeps the platform bus.
            log(f"{label}: cannot read {path}, skipping: {e}", err=True)
            continue
        new_content, n = rx.subn(ARM_JS_SUB, content)
        if n == 0:
            continue  # already patched, or the pattern is absent
        backup = path + ".bak"
        if not os.path.exists(backup):
            try:
                shutil.copy2(path, backup)
            except OSError as e:
                # The patch below goes ahead regardless, but without the .bak it cannot be undone.
                log(f"{label}: no backup of {path}: {e}", err=True)
        tmp = path + ".tmp"
        try:
            with open(tmp, "w") as f:
                f.write(new_content)
            os.replace(tmp, path)
            changed.append(f"{os.path.basename(path)} ({n}x)")
        except OSError as e:
            log(f"{label}: cannot write {path}: {e}", err=True)
    if changed:
        log(f"{label}: Arm joint_states -> manipulators in: {', '.join(changed)}")
    else:
        log(f"{label}: already manipulators (or pattern not found) - no change.")
    return bool(changed)


def run_root_tool(label, tool, args=(), *, missing):
    """Call a root-owned patcher the installer placed in /usr/local/bin, and relay its output.

    Never code out of /home/*: this service runs as root, so a user-writable workspace would hand root to whoever can
    write to it, through ``git pull`` even the remote.  A missing or failing patcher is a warning and ``False``,
    never an abort: it costs one patch, which is not worth the boot.

    :param missing: what the caller loses without the patcher, appended to the warning.  Keyword-only and without a
        default: a caller that cannot name the cost must not skip it quietly.
    """
    import subprocess

    if not os.path.isfile(tool):
        log(f"{label}: {tool} missing (run the installer again) - {missing}", err=True)
        return False
    try:
        out = subprocess.run([tool, *args], capture_output=True, text=True, timeout=60)
        for line in (out.stdout + out.stderr).splitlines():
            log(f"{label}: {line}")
        if out.returncode != 0:
            log(f"{label}: exit code {out.returncode}.", err=True)
            return False
        return True
    except (OSError, subprocess.TimeoutExpired) as e:
        log(f"{label}: call failed: {e}", err=True)
        return False


def run_realsense_patch(label):
    """Step 2: fit the Realsense macros to the a200-0553's camera: mesh URIs, the D435's mesh and collision box.

    See the header of ``scripts/patch_realsense.py``; the offboard image runs the same file."""
    return run_root_tool(
        label,
        "/usr/local/bin/realsense-patch",
        missing="the camera model is invisible in Foxglove, and its collision box sits ahead of the camera.",
    )


def run_rg6_moveit_patch(label):
    """Step 4: hook the RG6 into the generated robot.srdf.

    The patcher comes from the tools workspace.  It only checks moveit.yaml, whose gripper values come from
    robot.yaml.  It runs after clearpath-robot-generate and before clearpath-manipulators, the window of this
    service."""
    return run_root_tool(
        label,
        "/usr/local/bin/rg6-moveit-patch",
        # The model config the installer copies beside the tool: a boot service has no AMENT_PREFIX_PATH (R95).
        args=("--setup-path", "/etc/clearpath")
        + (("--model-config", RG6_MODEL_CONFIG) if os.path.isfile(RG6_MODEL_CONFIG) else ()),
        missing="MoveIt without the gripper (is tools built?).",
    )


def run_physics_patch(label):
    """Step 5: put joint dynamics and inertials into the apt descriptions the generator reads.

    See the header of ``scripts/patch_physics.py``.  It is called while its targets wait for a value (R47), so
    the call site has run before the day a value is filled in."""
    return run_root_tool(
        label,
        "/usr/local/bin/physics-patch",
        missing="descriptions stay as apt ships them.",
    )


def run_ride_height_patch(label):
    """Step 6: put this vehicle's loaded wheel radius under ``base_footprint``, before the generator reads it.

    See the header of ``scripts/patch_ride_height.py``."""
    return run_root_tool(
        label,
        "/usr/local/bin/ride-height-patch",
        missing="base_footprint stays on the NOMINAL wheel radius.",
    )


def run_platform_visuals_patch(label):
    """Step 7: make the wheels and the chassis look as on the a200-0553, before the generator runs.

    See the header of ``scripts/patch_platform_visuals.py``."""
    return run_root_tool(
        label,
        "/usr/local/bin/platform-visuals-patch",
        missing="the right wheels show their rim to the chassis, the chassis its greenish yellow.",
    )


def selftest():
    """Exercise the remap pattern without touching a file or needing ROS.

    Off the robot, what can be tested is whether the pattern hits what it must and spares what it must not.  The
    other steps call root-owned patchers, which have tests of their own.
    """
    # The remap pair as clearpath_manipulators writes it.
    src = (
        "            ('joint_states', PathJoinSubstitution(\n"
        "                ['/', namespace, 'platform', 'joint_states'])),\n"
        "            ('dynamic_joint_states', PathJoinSubstitution(\n"
        "                ['/', namespace, 'platform', 'dynamic_joint_states'])),\n"
    )
    out, n = ARM_JS_RX.subn(ARM_JS_SUB, src)
    assert n == 1, f"expected exactly one hit, got {n}"
    assert "'manipulators', 'joint_states'" in out, "arm JSB not remapped"
    assert "'platform', 'dynamic_joint_states'" in out, "dynamic_joint_states was touched"

    # Idempotent: a second run finds nothing left to do.
    assert ARM_JS_RX.subn(ARM_JS_SUB, out)[1] == 0, "not idempotent"

    # Double quotes and loose spacing are the same line to the pattern.
    assert ARM_JS_RX.subn(ARM_JS_SUB, '["platform" ,  "joint_states"]')[1] == 1, "quoting/spacing"

    print("boot_patches selftest: OK (arm joint_states remap)")
    return 0


def main() -> int:
    if "--selftest" in sys.argv[1:]:
        return selftest()
    log("start.")
    # Whatever robot.yaml can express is set there, with its reason beside it; the steps below cover the rest.
    run_realsense_patch("realsense")
    move_arm_joint_states("arm joint_states -> manipulators")
    # Steps 5 to 7 edit what the generator reads, so they run before step 4, which edits what it writes.
    run_physics_patch("physics")
    run_ride_height_patch("ride height")
    run_platform_visuals_patch("platform visuals")
    # robot.yaml has no lever for the SRDF: clearpath_config knows no 'srdf', and its gripper enum has no RG6.
    run_rg6_moveit_patch("rg6 moveit")
    log("done.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
