#!/usr/bin/env python3
"""patch_sensor_mesh_uri: rewrites Clearpath's Realsense mesh URIs from ``file://`` to ``package://``.

``clearpath_sensors_description`` writes ``file://$(find realsense2_description)/...`` where ``realsense2_description``
itself writes ``package://``.  The foxglove_bridge's ``asset_uri_allowlist`` serves only ``package://``, so without
this the camera model is missing from Foxglove's 3D panel; RViz, planning and collision checking are unaffected.
Neither "the URDF builds" nor "Foxglove shows it" proves the fix is unneeded: xacro never opens a mesh, and the patch
persists in the package files.  Only the .deb's content does (R25).  The robot and the offboard image run this same
file, so a difference between their URDFs never comes from the fix having run on one side only.

Invocations:
  Robot:    from boot_patches.py (per boot, after clearpath-robot-generate, before the consumers start)
  Offboard: offboard Dockerfile, at build time -- apt does not run again afterwards
  Manual:   sensor-mesh-uri-patch --dry-run

Self-contained, needs only python3 (no ROS, no PyYAML): the robot and the offboard image each run a copy of this file.
"""

from __future__ import annotations

import argparse
import glob
import os
import shutil
import sys
import tempfile

TAG = "patch_sensor_mesh_uri"

#: The mesh URI as Clearpath ships it, and what it becomes.  The package name is part of the anchor, not just the
#: scheme: ``rg6_description`` writes its meshes the same way and must be left alone.
MESH_URI_OLD = "file://$(find realsense2_description)"
MESH_URI_NEW = "package://realsense2_description"

#: A glob, not a fixed distro: the robot and the offboard image each bring their own, and a hard-coded one would stop
#: matching silently when either moves.
ROS_SHARE_GLOB = "/opt/ros/*/share"

#: The xacros to search, relative to one share directory; ``*.urdf.xacro`` keeps the ``.bak`` of an earlier run out
#: of the targets.
XACRO_RELGLOB = "clearpath_sensors_description/urdf/**/*.urdf.xacro"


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
    """Swap every occurrence in one xacro.

    :returns: ``"changed"`` if the file carried the old URI (and was, or would have been, rewritten), ``"clean"``
        if it did not, ``"failed"`` if it could not be read or rewritten.
    """
    try:
        with open(path) as f:
            content = f.read()
    except OSError as e:
        # Skipped rather than fatal, so the run still reports the files it DID reach -- but the patch this one was
        # meant to receive never lands, hence stderr and the nonzero exit in main().
        log(f"cannot read {path}, skipping: {e}", err=True)
        return "failed"
    if MESH_URI_OLD not in content:
        return "clean"
    if dry_run:
        log(f"dry run: {path} would change.")
        return "changed"
    try:
        atomic_write(path, content.replace(MESH_URI_OLD, MESH_URI_NEW))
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
        path
        for share in glob.glob(args.ros_share)
        for path in glob.glob(os.path.join(share, XACRO_RELGLOB), recursive=True)
    )

    # No URI left to swap is the steady state; no xacro at all means the package is gone or moved.  The nonzero exit
    # fails the offboard image build; the boot service (run_root_tool) only logs it.
    if not files:
        log(f"WARN: no sensor xacro under {args.ros_share}/{XACRO_RELGLOB} -- package missing or moved?", err=True)
        return 1

    results = [(os.path.basename(p), patch_file(p, args.dry_run)) for p in files]
    changed = [name for name, result in results if result == "changed"]
    failed = [name for name, result in results if result == "failed"]
    if changed:
        did = "would set package:// in" if args.dry_run else "package:// set in"
        log(f"{did}: {', '.join(changed)} ({len(files)} xacros checked).")
    elif not failed:
        log(f"already package:// -- no change ({len(files)} xacros checked).")
    if failed:
        log(f"failed to patch: {', '.join(failed)} -- mesh URIs there may still be file://.", err=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
