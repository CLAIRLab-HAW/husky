#!/usr/bin/env python3
"""patch_platform_visuals: makes Clearpath's platform look like the a200-0553 -- rims outward and real, its colors.

The right wheels' visual is turned by pi about z: the indoor wheel mesh is one-sided along the axle, and the real
Husky mounts the same wheel turned, not mirrored, so the tread runs the right way.  The visuals of the indoor wheel
and the chassis point at ``husky_extras_description``'s meshes, which carry the real rims, the tread radius and the
colors that one URDF material per link cannot.  Only visuals change: no frame, joint, inertial or collision.
robot.yaml reaches none of these literals, so the macros are patched after apt and before the generator,
idempotently, with a ``.bak``; an anchor that stops matching is reported, never guessed.

Invocations:
    Robot:    from boot_patches.py (per boot, before clearpath-robot-generate)
    Offboard: offboard entrypoint.sh, before the generate_* runs
    Manual:   platform-visuals-patch --dry-run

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

TAG = "patch_platform_visuals"

#: Written above every line this patcher rewrites, so a reader of an apt-owned file sees where it came from.  Fixed
#: text, not the module's name: the check for an already patched file looks for it.  XML forbids a double dash in a
#: comment.
MARKER = "<!-- husky-custom-setup:a200_look_patch -->"

#: The visual origin as both wheel macros ship it, and what it becomes.  Without the ``<visual>`` tag in front the
#: line is not unique, so the anchor below includes it.
ORIGIN_OLD = '<origin xyz="0 0 0" rpy="0 0 0" />'
ORIGIN_NEW = '<origin xyz="0 0 0" rpy="0 0 ${pi if \'right\' in prefix else 0}" />'

#: ``<visual>`` and the origin on the line directly below it; group 2 keeps that line's indentation.
VISUAL_ORIGIN_RX = re.compile(r"(<visual>[ \t]*\n)([ \t]*)" + re.escape(ORIGIN_OLD))

#: The chassis visual's mesh as ``a200.urdf.xacro`` ships it, and the recolored one in ``husky_extras_description``.
CHASSIS_MESH_OLD = '<mesh filename="package://clearpath_platform_description/meshes/a200/top_chassis.dae" />'
CHASSIS_MESH_NEW = '<mesh filename="package://husky_extras_description/meshes/a200_top_chassis.dae" />'

#: The chassis link's visual up to the mesh line; group 2 keeps its indentation.  The link name is part of the anchor,
#: so another link with the same mesh is never touched.
CHASSIS_VISUAL_RX = re.compile(
    r'(<link name="top_chassis_link">\s*<visual>(?:(?!</visual>).)*?\n)([ \t]*)' + re.escape(CHASSIS_MESH_OLD), re.S
)

#: The indoor wheel visual's mesh as ``indoor.urdf.xacro`` ships it, and the a200-0553's wheel in
#: ``husky_extras_description``: Clearpath's tire at the measured tread radius on the real rims.
WHEEL_MESH_OLD = '<mesh filename="package://clearpath_platform_description/meshes/a200/wheels/indoor.dae" />'
WHEEL_MESH_NEW = '<mesh filename="package://husky_extras_description/meshes/a200_indoor_wheel.dae" />'

#: The wheel link's visual up to the mesh line; group 2 keeps its indentation.  It spans the marker and the turned
#: origin :func:`patch_wheel_text` puts there, so the two edits compose in any order.
WHEEL_VISUAL_RX = re.compile(r"(<visual>(?:(?!</visual>).)*?\n)([ \t]*)" + re.escape(WHEEL_MESH_OLD), re.S)

#: A glob, not a fixed distro: the robot and the offboard image each bring their own, and a hard-coded one would stop
#: matching silently when either moves.
ROS_SHARE_GLOB = "/opt/ros/*/share"

PACKAGE = "clearpath_platform_description"

#: Both wheel macros, since robot.yaml picks the fitted one.  Named, not globbed: a variant upstream renames has to be
#: reported, which a glob would just stop finding.
VARIANTS = ("indoor", "outdoor")
XACRO_REL = "urdf/a200/drivetrain/wheels/{variant}.urdf.xacro"
CHASSIS_REL = "urdf/a200/a200.urdf.xacro"


def log(msg, err=False):
    """Log line (stdout/stderr); captured by journald via SyslogIdentifier on the robot."""
    print(f"{TAG}: {msg}", file=(sys.stderr if err else sys.stdout), flush=True)


def atomic_write(path, content):
    """Write ``content`` over ``path`` atomically, keeping the first ``.bak``.

    The backup is taken once, so it stays the pristine apt copy, whichever patcher edits the file first.  A backup
    that cannot be written does not stop the rewrite: the fix outranks the undo record.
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


def patch_wheel_text(content):
    """Turn the visual origin of one wheel macro (:func:`_swap`)."""
    return _swap(content, VISUAL_ORIGIN_RX, ORIGIN_NEW, "visual origin(s)")


def patch_chassis_text(content):
    """Point the ``top_chassis_link`` visual of ``a200.urdf.xacro`` at the recolored chassis mesh (:func:`_swap`)."""
    return _swap(content, CHASSIS_VISUAL_RX, CHASSIS_MESH_NEW, "chassis visual mesh(es)")


def patch_wheel_mesh_text(content):
    """Point the visual of the indoor wheel macro at the a200-0553's wheel mesh (:func:`_swap`); it matches with the
    visual origin turned or not, so the order of the two does not matter."""
    return _swap(content, WHEEL_VISUAL_RX, WHEEL_MESH_NEW, "wheel visual mesh(es)")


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


def targets(share):
    """``(path, edits)`` for every file this patcher edits in one share directory."""
    package = os.path.join(share, PACKAGE)
    turn = (patch_wheel_text, "the right wheels' visual turned by pi about z")
    rims = (patch_wheel_mesh_text, "the indoor wheel mesh swapped for the a200-0553's rims and tread radius")
    wheels = [
        (os.path.join(package, XACRO_REL.format(variant=v)), [turn, rims] if v == "indoor" else [turn])
        for v in VARIANTS
    ]
    chassis = (patch_chassis_text, "the chassis mesh swapped for the recolored one")
    return [*wheels, (os.path.join(package, CHASSIS_REL), [chassis])]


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
    # Finding nothing is an error: the platform would fall back to the upstream look unseen.  The nonzero exit is what
    # the offboard entrypoint and the boot service (run_root_tool) log; neither stops on it.
    if not shares:
        log(f"WARN: no {PACKAGE} under {args.ros_share} -- package missing or moved?", err=True)
        return 1

    results = []
    for share in shares:
        for path, edits in targets(share):
            if not os.path.isfile(path):
                log(f"WARN: no {os.path.basename(path)} at {path} -- upstream renamed or moved it?", err=True)
                results += [(path, what, "failed") for _, what in edits]
                continue
            results += [(path, what, status) for what, status in patch_file(path, edits, args.dry_run)]

    changed = [f"{os.path.basename(p)} ({look})" for p, look, result in results if result == "changed"]
    failed = [f"{os.path.basename(p)} ({look})" for p, look, result in results if result == "failed"]
    if changed:
        did = "would patch" if args.dry_run else "patched"
        log(f"{did}: {', '.join(changed)}.")
    elif not failed:
        log(f"platform visuals already patched -- no change ({len(results)} edit(s) checked).")
    if failed:
        log(f"failed to patch: {', '.join(failed)} -- that part of the platform keeps the upstream look.", err=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
