#!/usr/bin/env python3
"""patch_ride_height: puts this vehicle's loaded tire radius under ``base_footprint`` in the a200 description.

Clearpath derives ``base_footprint``, the ground reference of every calibrated height, from the nominal wheel radius;
under the UR5 and the RG6 the tires deflect by ``SQUISH_M``.  The offset belongs to the ride height, not to a
``top_plate`` mount in robot.yaml: that would sink the deck into the chassis and put every MoveIt state in collision.
robot.yaml has no lever for the ground reference, so the package xacro is patched after apt and before the generator,
idempotently, with a ``.bak``.  How the value was measured is in ``setup/CHANGELOG.md``.

Invocations:
    Robot:    from boot_patches.py (per boot, before clearpath-robot-generate)
    Offboard: offboard entrypoint.sh, before the generate_* runs
    Manual:   ride-height-patch --dry-run

Self-contained, needs only python3 (no ROS, no PyYAML): the robot and the offboard image each run a copy of this file.
"""

from __future__ import annotations

import argparse
import glob
import os
import shutil
import sys
import tempfile

TAG = "patch_ride_height"

#: Tire deflection under the UR5 and the RG6 (m), subtracted from the nominal radius: the wheel center sits this much
#: closer to the ground than an undeflected tire would put it.
SQUISH_M = 0.031

#: The ``base_footprint`` origin as Clearpath ships it, and what it becomes.  The whole attribute is the anchor, so
#: ``${front_wheel_radius * 2}`` in the same file, the rolling diameter odometry uses, stays untouched.
ORIGIN_OLD = '<origin xyz="0 0 ${wheel_vertical_offset - front_wheel_radius}" rpy="0 0 0" />'
ORIGIN_NEW = f'<origin xyz="0 0 ${{wheel_vertical_offset - (front_wheel_radius - {SQUISH_M})}}" rpy="0 0 0" />'

#: A glob, not a fixed distro: the robot and the offboard image each bring their own, and a hard-coded one would stop
#: matching silently when either moves.
ROS_SHARE_GLOB = "/opt/ros/*/share"

#: The xacro that computes the ground reference; the full name keeps the ``.bak`` of an earlier run out of the targets.
XACRO_RELGLOB = "clearpath_platform_description/urdf/a200/a200.urdf.xacro"


def log(msg, err=False):
    """Log line (stdout/stderr); captured by journald via SyslogIdentifier on the robot."""
    print(f"{TAG}: {msg}", file=(sys.stderr if err else sys.stdout), flush=True)


def atomic_write(path, content):
    """Write ``content`` over ``path`` atomically, keeping the first ``.bak``.

    The backup is taken once, so it stays the pristine apt copy a diff shows a boot's change against.  A backup that
    cannot be written does not stop the rewrite: the fix outranks the undo record.
    """
    backup = path + ".bak"
    if not os.path.exists(backup):
        try:
            shutil.copy2(path, backup)
            log(f"backup written: {backup}")
        except OSError as e:
            # The write below goes ahead regardless, but without the .bak it cannot be undone -- hence stderr.
            log(f"no backup of {path}: {e}", err=True)
    fd, tmp = tempfile.mkstemp(dir=os.path.dirname(path) or ".", suffix=".tmp")
    try:
        with os.fdopen(fd, "w") as f:
            f.write(content)
        shutil.copymode(path, tmp)
        os.replace(tmp, path)
    except Exception:
        if os.path.exists(tmp):
            os.remove(tmp)
        raise


def patch_file(path, dry_run):
    """Swap the ``base_footprint`` origin in one xacro.

    :returns: ``"changed"`` if the file carried the nominal origin (and was, or would have been, rewritten),
        ``"clean"`` if the loaded radius is already in place, ``"failed"`` if it could not be read or written, or
        carries neither form: an upstream rewrite of the line must not drop the ground reference to nominal quietly.
    """
    try:
        with open(path) as f:
            content = f.read()
    except OSError as e:
        # Skipped rather than fatal, so the run still reports the files it DID reach -- but the patch this one was
        # meant to receive never lands, hence stderr and the nonzero exit in main().
        log(f"cannot read {path}, skipping: {e}", err=True)
        return "failed"
    if ORIGIN_NEW in content:
        return "clean"
    if ORIGIN_OLD not in content:
        log(
            f"{path}: neither the nominal nor the loaded base_footprint origin found -- upstream moved the line?",
            err=True,
        )
        return "failed"
    if dry_run:
        log(f"dry run: {path} would change.")
        return "changed"
    try:
        atomic_write(path, content.replace(ORIGIN_OLD, ORIGIN_NEW))
    except OSError as e:
        log(f"cannot write {path}: {e}", err=True)
        return "failed"
    return "changed"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--ros-share",
        default=ROS_SHARE_GLOB,
        help=f"glob of the ROS share directories to patch in (default: {ROS_SHARE_GLOB})",
    )
    parser.add_argument("--dry-run", action="store_true", help="report what would change, write nothing")
    args = parser.parse_args(argv)

    files = sorted(
        path for share in glob.glob(args.ros_share) for path in glob.glob(os.path.join(share, XACRO_RELGLOB))
    )
    # No xacro means the package is gone or moved, and base_footprint would fall back to the nominal radius unseen.
    # The nonzero exit is what the offboard entrypoint and the boot service (run_root_tool) log; neither stops on it.
    if not files:
        log(f"WARN: no a200 xacro under {args.ros_share}/{XACRO_RELGLOB} -- package missing or moved?", err=True)
        return 1

    results = [(os.path.basename(p), patch_file(p, args.dry_run)) for p in files]
    changed = [name for name, result in results if result == "changed"]
    failed = [name for name, result in results if result == "failed"]
    if changed:
        did = "would set" if args.dry_run else "set"
        log(f"{did} the loaded wheel radius (-{SQUISH_M * 1000:.0f} mm) in: {', '.join(changed)}.")
    elif not failed:
        log(f"loaded wheel radius already in place -- no change ({len(files)} xacro(s) checked).")
    if failed:
        log(f"failed to patch: {', '.join(failed)} -- base_footprint there is the NOMINAL ground reference.", err=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
