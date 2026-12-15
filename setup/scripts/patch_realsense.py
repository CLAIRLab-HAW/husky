#!/usr/bin/env python3
"""patch_realsense: fits Clearpath's Realsense macros to the a200-0553's camera.

The mesh URIs go from ``file://$(find realsense2_description)`` to ``package://``: the foxglove_bridge's
``asset_uri_allowlist`` serves only ``package://``, so without it the camera model is missing from Foxglove.  Neither
"the URDF builds" nor "Foxglove shows it" proves that unneeded; only the .deb's content does (R25).  The D435's visual
points at ``husky_extras_description``'s colored mesh, in the frame of Realsense's, and its collision box moves back
onto the camera's visual body, its front face on the glass.  robot.yaml reaches none of these literals, so the package
xacros are patched after apt, idempotently, with a ``.bak``; an anchor that stops matching is reported, never guessed.

Invocations:
    Robot:    from boot_patches.py (per boot, step 2)
    Offboard: offboard Dockerfile, at build time -- apt does not run again afterwards
    Manual:   realsense-patch --dry-run

Self-contained, needs only python3 (no ROS, no PyYAML): the robot and the offboard image each run a copy of this file.
"""

from __future__ import annotations

import argparse
import glob
import os
import re
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

TAG = "patch_realsense"

#: Written above every line the D435 edits rewrite, so a reader of an apt-owned file sees where it came from.  Fixed
#: text, not the module's name: the check for an already patched file looks for it.  XML forbids a double dash in a
#: comment.
MARKER = "<!-- husky-custom-setup:a200_look_patch -->"

#: The mesh URI as Clearpath ships it, and what it becomes.  The package name is part of the anchor, not just the
#: scheme: ``rg6_description`` writes its meshes the same way and must be left alone.
MESH_URI_OLD = "file://$(find realsense2_description)"
MESH_URI_NEW = "package://realsense2_description"

#: The D435 visual's mesh once the URI is rewritten, and the a200-0553's colored D435 in ``husky_extras_description``,
#: in the same frame.
D435_MESH_OLD = '<mesh filename="package://realsense2_description/meshes/d435.dae" />'
D435_MESH_NEW = '<mesh filename="package://husky_extras_description/meshes/d435.dae" />'

#: The camera link's visual up to the mesh line; group 2 keeps its indentation.  The link name is part of the anchor:
#: only the mesh in ``${name}_link``'s ``use_mesh`` branch.
D435_VISUAL_RX = re.compile(
    r'(<link name="\$\{name\}_link">\s*<visual>(?:(?!</visual>).)*?\n)([ \t]*)' + re.escape(D435_MESH_OLD), re.S
)

#: The D435 collision box's origin as shipped, centered on the link along x, and the one that puts its front face on
#: the glass, where the visual body starts.  Upstream's own offsets rather than a literal, so the box follows them.
D435_COLLISION_ORIGIN_OLD = '<origin xyz="0 ${-d435_cam_depth_py} 0" rpy="0 0 0"/>'
D435_COLLISION_ORIGIN_NEW = (
    '<origin xyz="${d435_zero_depth_to_glass + d435_glass_to_front - d435_cam_depth/2} ${-d435_cam_depth_py} 0" '
    'rpy="0 0 0"/>'
)

#: The camera link up to its ``<collision>`` and the origin line below it; group 2 keeps its indentation.  The same
#: line stands in the visual's ``use_mesh:=false`` branch, which stays as upstream ships it.
D435_COLLISION_RX = re.compile(
    r'(<link name="\$\{name\}_link">(?:(?!</link>).)*?<collision>[ \t]*\n)([ \t]*)'
    + re.escape(D435_COLLISION_ORIGIN_OLD),
    re.S,
)

#: A glob, not a fixed distro: the robot and the offboard image each bring their own, and a hard-coded one would stop
#: matching silently when either moves.
ROS_SHARE_GLOB = "/opt/ros/*/share"

PACKAGE = "clearpath_sensors_description"

#: The xacros to search, relative to the package; ``*.urdf.xacro`` keeps the ``.bak`` of an earlier run out of the
#: targets.
XACRO_RELGLOB = "urdf/**/*.urdf.xacro"
D435_REL = "urdf/intel/d435.urdf.xacro"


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


def _swap(content, rx, new, what):
    """Put ``new`` and the marker above it where ``rx`` matches exactly once.

    String surgery rather than an XML round trip, for the reason ``patch_physics.element_spans`` gives;
    well-formedness is checked on the result.  ``rx`` keeps everything up to the rewritten line in group 1 and that
    line's indentation in group 2.

    :returns: ``(content, status)`` -- status is ``"changed"``, ``"clean"`` (already rewritten) or a reason string
        for a failure (anchor missing or ambiguous, result not well-formed); ``content`` is unchanged unless the
        status is ``"changed"``.
    """
    if MARKER in content and new in content:
        return content, "clean"
    hits = len(rx.findall(content))
    if hits != 1:
        # Zero is an upstream rewrite of the line, more than one a macro shape this patcher was not written against.
        # Either way nothing is guessed.
        return content, f"{hits} {what} of the shipped form found, expected exactly 1 -- upstream changed?"
    patched = rx.sub(lambda m: f"{m.group(1)}{m.group(2)}{MARKER}\n{m.group(2)}{new}", content)
    try:
        ET.fromstring(patched)
    except ET.ParseError as e:
        return content, f"the patched text is not well-formed ({e}) -- nothing written"
    return patched, "changed"


def patch_uri_text(content):
    """Rewrite every Realsense mesh URI in one xacro to ``package://``."""
    if MESH_URI_OLD not in content:
        return content, "clean"
    return content.replace(MESH_URI_OLD, MESH_URI_NEW), "changed"


def patch_d435_text(content):
    """Point the camera link's visual of the D435 macro at the colored D435 mesh (:func:`_swap`)."""
    return _swap(content, D435_VISUAL_RX, D435_MESH_NEW, "D435 visual mesh(es)")


def patch_d435_collision_text(content):
    """Move the D435 macro's collision box back along x onto the camera's visual body (:func:`_swap`)."""
    return _swap(content, D435_COLLISION_RX, D435_COLLISION_ORIGIN_NEW, "D435 collision origin(s)")


def edits(is_d435):
    """``(patcher, what it fixes)`` for one xacro, in order: the URI first, as the D435 mesh anchor is its result."""
    found = [(patch_uri_text, "mesh URIs set to package://")]
    if is_d435:
        found += [
            (patch_d435_text, "the D435 mesh swapped for the colored one"),
            (patch_d435_collision_text, "the D435 collision box moved back onto its visual body"),
        ]
    return found


def patch_file(path, edits, dry_run):
    """Apply ``edits``, ``(patcher, what it fixes)`` pairs, to one file, each on its own, and write the file once.

    An edit whose anchor fails is logged and left out, so it does not hold back another in the same file.

    :returns: ``(what it fixes, status)`` per edit, status ``"changed"``, ``"clean"`` or ``"failed"``.
    """
    try:
        with open(path, encoding="utf-8") as f:
            content = f.read()
    except OSError as e:
        log(f"cannot read {path}, skipping: {e}", err=True)
        return [(what, "failed") for _, what in edits]
    results = []
    for patcher, what in edits:
        patched, status = patcher(content)
        if status in ("changed", "clean"):
            content = patched
            results.append((what, status))
        else:
            log(f"{path}: {status}", err=True)
            results.append((what, "failed"))
    if not any(status == "changed" for _, status in results):
        return results
    if dry_run:
        log(f"dry run: {path} would change.")
        return results
    try:
        atomic_write(path, content)
    except OSError as e:
        log(f"cannot write {path}: {e}", err=True)
        return [(what, "failed" if status == "changed" else status) for what, status in results]
    return results


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--ros-share",
        default=ROS_SHARE_GLOB,
        help=f"glob of the ROS share directories to patch in (default: {ROS_SHARE_GLOB})",
    )
    parser.add_argument("--dry-run", action="store_true", help="report what would change, write nothing")
    args = parser.parse_args(argv)

    shares = sorted(share for share in glob.glob(args.ros_share) if os.path.isdir(os.path.join(share, PACKAGE)))
    # No package is an error: the camera would fall back to the upstream model unseen.  The nonzero exit fails the
    # offboard image build; the boot service (run_root_tool) only logs it.
    if not shares:
        log(f"WARN: no {PACKAGE} under {args.ros_share} -- package missing or moved?", err=True)
        return 1

    results = []
    for share in shares:
        d435 = os.path.join(share, PACKAGE, D435_REL)
        if not os.path.isfile(d435):
            log(f"WARN: no {os.path.basename(d435)} at {d435} -- upstream renamed or moved it?", err=True)
            results.append((d435, "the D435 macro", "failed"))
        xacros = sorted(glob.glob(os.path.join(share, PACKAGE, XACRO_RELGLOB), recursive=True))
        for path in xacros:
            results += [(path, what, status) for what, status in patch_file(path, edits(path == d435), args.dry_run)]

    changed = [f"{os.path.basename(p)} ({what})" for p, what, status in results if status == "changed"]
    failed = [f"{os.path.basename(p)} ({what})" for p, what, status in results if status == "failed"]
    if changed:
        did = "would patch" if args.dry_run else "patched"
        log(f"{did}: {', '.join(changed)}.")
    elif not failed:
        log(f"Realsense macros already patched -- no change ({len(results)} edit(s) checked).")
    if failed:
        log(f"failed to patch: {', '.join(failed)} -- that part keeps the upstream form.", err=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
