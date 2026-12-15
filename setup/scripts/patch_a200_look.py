#!/usr/bin/env python3
"""patch_a200_look: makes the a200 look like the a200-0553 -- rims outward and real, chassis and camera in its colors.

The right wheels' visual is turned by pi about z: the indoor wheel mesh is one-sided along the axle, and the real
Husky mounts the same wheel turned, not mirrored, so the tread runs the right way.  The visuals of the indoor wheel,
the chassis and the wrist D435 point at ``husky_extras_description``'s meshes, which carry the real rims, the tread
radius and the colors that one URDF material per link cannot.  The D435's collision box moves back onto the camera's
visual body, its front face on the glass; it is the one collision edit, and no frame, joint or inertial changes.
robot.yaml reaches none of these literals, so the macros are patched after apt and before the generator,
idempotently, with a ``.bak``; an anchor that stops matching is reported, never guessed.

Invocations:
  Robot:    from boot_patches.py (per boot, before clearpath-robot-generate)
  Offboard: offboard entrypoint.sh, before the generate_* runs
  Manual:   a200-look-patch --dry-run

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

TAG = "patch_a200_look"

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

#: The D435 visual's mesh in either form, from apt or after ``patch_sensor_mesh_uri``, so the two compose in any
#: order; and the a200-0553's colored D435 in ``husky_extras_description``, in the same frame.
D435_MESH_OLD = re.compile(
    r'<mesh filename="(?:file://\$\(find realsense2_description\)|package://realsense2_description)'
    r'/meshes/d435\.dae" />'
)
D435_MESH_NEW = '<mesh filename="package://husky_extras_description/meshes/d435.dae" />'

#: The camera link's visual up to the mesh line; group 2 keeps its indentation.  The link name is part of the anchor,
#: as for the chassis: only the mesh in ``${name}_link``'s ``use_mesh`` branch.
D435_VISUAL_RX = re.compile(
    r'(<link name="\$\{name\}_link">\s*<visual>(?:(?!</visual>).)*?\n)([ \t]*)' + D435_MESH_OLD.pattern, re.S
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

PACKAGE = "clearpath_platform_description"
SENSORS_PACKAGE = "clearpath_sensors_description"

#: Both wheel macros, since robot.yaml picks the fitted one.  Named, not globbed: a variant upstream renames has to be
#: reported, which a glob would just stop finding.
VARIANTS = ("indoor", "outdoor")
XACRO_REL = "urdf/a200/drivetrain/wheels/{variant}.urdf.xacro"
CHASSIS_REL = "urdf/a200/a200.urdf.xacro"
D435_REL = "urdf/intel/d435.urdf.xacro"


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


def _well_formed(content, patched):
    """``(patched, "changed")`` if ``patched`` parses as XML, else the untouched ``content`` and the reason."""
    try:
        ET.fromstring(patched)
    except ET.ParseError as e:
        return content, f"the patched text is not well-formed ({e}) -- nothing written"
    return patched, "changed"


def _swap(content, rx, new, what):
    """Put ``new`` and the marker above it where ``rx`` matches exactly once.

    String surgery rather than an XML round trip, for the reason ``patch_urdf_physics.element_spans`` gives;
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
    return _well_formed(content, rx.sub(lambda m: f"{m.group(1)}{m.group(2)}{MARKER}\n{m.group(2)}{new}", content))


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


def patch_d435_text(content):
    """Point the camera link's visual of the D435 macro at the a200-0553's colored D435 mesh (:func:`_swap`); it
    matches the mesh line with ``patch_sensor_mesh_uri`` applied or not, so the order of the two does not matter."""
    return _swap(content, D435_VISUAL_RX, D435_MESH_NEW, "D435 visual mesh(es)")


def patch_d435_collision_text(content):
    """Move the D435 macro's collision box back along x onto the camera's visual body (:func:`_swap`); it matches
    with the visual's mesh swapped by :func:`patch_d435_text` or not, so the order of the two does not matter."""
    return _swap(content, D435_COLLISION_RX, D435_COLLISION_ORIGIN_NEW, "D435 collision origin(s)")


def patch_file(path, patcher, dry_run):
    """Apply ``patcher`` (:func:`patch_wheel_text`, :func:`patch_wheel_mesh_text`, :func:`patch_chassis_text`,
    :func:`patch_d435_text` or :func:`patch_d435_collision_text`) to one file.

    :returns: ``"changed"``, ``"clean"`` or ``"failed"`` -- the last one when the file cannot be read or written or
        the anchor does not match, each logged on stderr with the reason.
    """
    try:
        with open(path, encoding="utf-8") as f:
            content = f.read()
    except OSError as e:
        log(f"cannot read {path}, skipping: {e}", err=True)
        return "failed"
    patched, status = patcher(content)
    if status == "clean":
        return "clean"
    if status != "changed":
        log(f"{path}: {status}", err=True)
        return "failed"
    if dry_run:
        log(f"dry run: {path} would change.")
        return "changed"
    try:
        atomic_write(path, patched)
    except OSError as e:
        log(f"cannot write {path}: {e}", err=True)
        return "failed"
    return "changed"


def targets(share):
    """``(path, patcher, what it fixes)`` for every edit in one share directory, one entry per edit, so an upstream
    rewrite of one does not hold back another in the same file."""
    package = os.path.join(share, PACKAGE)
    wheels = "the right wheels' visual turned by pi about z"
    macros = [(os.path.join(package, XACRO_REL.format(variant=v)), patch_wheel_text, wheels) for v in VARIANTS]
    indoor = os.path.join(package, XACRO_REL.format(variant="indoor"))
    camera = os.path.join(share, SENSORS_PACKAGE, D435_REL)
    return [
        *macros,
        (indoor, patch_wheel_mesh_text, "the indoor wheel mesh swapped for the a200-0553's rims and tread radius"),
        (os.path.join(package, CHASSIS_REL), patch_chassis_text, "the chassis mesh swapped for the recolored one"),
        (camera, patch_d435_text, "the D435 mesh swapped for the colored one"),
        (camera, patch_d435_collision_text, "the D435 collision box moved back onto its visual body"),
    ]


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
    # Finding nothing is an error: the a200 would fall back to the upstream look unseen.  The nonzero exit is what the
    # offboard entrypoint and the boot service (run_root_tool) log; neither stops on it.
    if not shares:
        log(f"WARN: no {PACKAGE} under {args.ros_share} -- package missing or moved?", err=True)
        return 1

    results = []
    for share in shares:
        for path, patcher, look in targets(share):
            if not os.path.isfile(path):
                log(f"WARN: no {os.path.basename(path)} at {path} -- upstream renamed or moved it?", err=True)
                results.append((path, look, "failed"))
                continue
            results.append((path, look, patch_file(path, patcher, args.dry_run)))

    changed = [f"{os.path.basename(p)} ({look})" for p, look, result in results if result == "changed"]
    failed = [f"{os.path.basename(p)} ({look})" for p, look, result in results if result == "failed"]
    if changed:
        did = "would patch" if args.dry_run else "patched"
        log(f"{did}: {', '.join(changed)}.")
    elif not failed:
        log(f"a200 look already patched -- no change ({len(results)} edit(s) checked).")
    if failed:
        log(f"failed to patch: {', '.join(failed)} -- that part of the a200 keeps the upstream look.", err=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
