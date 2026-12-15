#!/usr/bin/env python3
"""patch_urdf_physics: puts physical properties into descriptions that ship without them.

The UR joints carry ``<dynamics damping="0" friction="0"/>`` hard-coded in ``ur_macro.xacro``, the wheel joints no
``<dynamics>`` and ``top_plate_link`` no ``<inertial>``; robot.yaml has no lever for any of them.  The URDF is
expanded from the package macros at launch, so the edit has to land in the macro itself, after apt and before the
generator, idempotently, with a ``.bak``.

Every target stands with ``fragment=None`` until it is measured (R47): it is reported and nothing is written, since
an invented damping reads like a measured one.  ``ARM_DAMPING`` in ``clair.maniskill.robot.physics`` is no such value:
it is the drive's D gain, not passive drag inside the joint.

Invocations:
  Robot:    from boot_patches.py (per boot, before clearpath-robot-generate)
  Offboard: offboard entrypoint.sh, before the generate_* runs
  Manual:   urdf-physics-patch --dry-run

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

TAG = "patch_urdf_physics"

#: Written next to every element this patcher touches, so a reader of an apt-owned file sees where the line came from.
#: Fixed text, not the module's name: a refresh finds earlier blocks by it.  XML forbids a double dash in a comment.
MARKER = "<!-- husky-custom-setup:urdf_physics_patch -->"

#: A glob, not a fixed distro: the robot and the offboard image each bring their own, and a hard-coded one would stop
#: matching silently when either moves.
ROS_SHARE_GLOB = "/opt/ros/*/share"


class Target:
    """One element that has to gain, or keep, a physical property.

    :param package: ROS package the description belongs to.
    :param relpath: file inside the package's share directory.
    :param element: ``joint`` or ``link`` -- what carries the property.
    :param name: the ``name=`` attribute VERBATIM as the xacro writes it, ``${...}`` substitutions included.  The
        file is not expanded here, so the literal is what has to match.
    :param child: tag of the property element (``dynamics``, ``inertial``).
    :param fragment: the XML to write, or ``None`` when the value has not been measured -- then the target is
        reported and skipped, never guessed.
    :param why: what the value would be for; printed with a skip, so the log names the outstanding measurement.
    """

    def __init__(self, package, relpath, element, name, child, fragment, why):
        self.package = package
        self.relpath = relpath
        self.element = element
        self.name = name
        self.child = child
        self.fragment = fragment
        self.why = why

    def __str__(self):
        return f"{self.package}/{self.relpath} {self.element} {self.name} <{self.child}>"


#: The UR joints.  ``ur_macro.xacro`` already writes a zero ``<dynamics>`` into each, so a value replaces it.  Zero is
#: not neutral: MuJoCo lets a position-driven joint without passive damping oscillate (R47).
_UR_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow",
    "wrist_1",
    "wrist_2",
    "wrist_3",
)

TARGETS = [
    Target(
        package="ur_description",
        relpath="urdf/ur_macro.xacro",
        element="joint",
        name="${tf_prefix}" + f"{joint}_joint",
        child="dynamics",
        # R47; the ManiSkill controller gains are not this value (see the module docstring).
        fragment=None,
        why="viscous damping and Coulomb friction of the UR5 joint (R47)",
    )
    for joint in _UR_JOINTS
]

TARGETS += [
    #: Both wheel variants: robot.yaml picks the fitted one and this patcher does not read it.  Patching the unused
    #: variant costs nothing; missing the used one would be silent.
    Target(
        package="clearpath_platform_description",
        relpath=f"urdf/a200/drivetrain/wheels/{variant}.urdf.xacro",
        element="joint",
        name="${prefix}_wheel_joint",
        child="dynamics",
        fragment=None,
        why=f"rolling resistance of the {variant} wheel (R47)",
    )
    for variant in ("outdoor", "indoor")
]

TARGETS.append(
    #: ``top_plate_link`` has a collision mesh and no mass, so ``clair.twin.urdf_mujoco._ensure_inertial`` substitutes
    #: one.  The mesh cannot settle it: the plate is sheet metal, and a solid mesh at any density overstates it.
    Target(
        package="clearpath_platform_description",
        relpath="urdf/a200/attachments/top_plate.urdf.xacro",
        element="link",
        name="${name}_link",
        child="inertial",
        fragment=None,
        why="mass and inertia of the a200 top plate (R47)",
    )
)


def log(msg, err=False):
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


def element_spans(content, element, name):
    """Character ranges of every ``<element name="NAME"> ... </element>`` in ``content``.

    String surgery rather than an XML round trip: ElementTree would reformat every untouched line of a file this
    workspace does not own and drop its comments, which turns the ``.bak`` diff into noise.  Well-formedness is
    checked on the result.  All spans, not the first: a macro may define the same link in several ``<xacro:if>``
    branches, as the a200 top plate does, and only one of them is fitted.

    :returns: list of ``(start, end)``, ``end`` at the start of the closing tag; empty if the element is absent.
    :raises ValueError: if the element does not close, or nests one of its own kind, whose closing tag the search
        would take for its own.
    """
    spans = []
    for opening in re.finditer(rf"<{element}\s[^>]*name=\"{re.escape(name)}\"[^>]*>", content):
        closing = content.find(f"</{element}>", opening.end())
        if closing < 0:
            raise ValueError(f"{element} {name!r} does not close")
        if re.search(rf"<{element}\s", content[opening.end() : closing]):
            raise ValueError(f"{element} {name!r} contains a nested <{element}> -- the span cannot be trusted")
        spans.append((opening.end(), closing))
    return spans


def apply_target(content, target):
    """Insert or refresh ``target``'s property element inside its named element.

    Every occurrence, from the back, so an earlier span's offsets survive a later span's edit.

    :returns: ``(content, action)`` -- action is one of ``inserted``, ``refreshed``, ``unchanged``, ``absent``.
    """
    spans = element_spans(content, target.element, target.name)
    if not spans:
        return content, "absent"

    actions = set()
    for start, end in reversed(spans):
        body = content[start:end]

        # The closing tag's indentation, so an inserted block lands where a human would put it.
        trailing = re.search(r"\n([ \t]*)$", body)
        indent = (trailing.group(1) if trailing else "  ") + "  "
        block = f"{MARKER}\n{indent}{target.fragment}"

        # Self-closing or with a body, as two branches: a single non-greedy ``.*?`` would stop at a nested child's
        # ``/>``, such as the ``<origin/>`` inside ``<inertial>``.  ``[^>]*`` keeps a branch inside the opening tag.
        pattern = rf"[ \t]*(?:{re.escape(MARKER)}\s*)?<{target.child}\b(?:[^>]*/>|[^>]*>.*?</{target.child}>)"
        existing = re.search(pattern, body, re.S)
        if existing is None:
            stripped = body.rstrip(" \t")
            new_body = stripped + indent + block + "\n" + body[len(stripped) :]
            actions.add("inserted")
        elif existing.group(0).strip() == block.strip():
            actions.add("unchanged")
            continue
        else:
            new_body = body[: existing.start()] + indent + block + body[existing.end() :]
            actions.add("refreshed")
        content = content[:start] + new_body + content[end:]

    if actions == {"unchanged"}:
        return content, "unchanged"
    return content, "/".join(sorted(actions - {"unchanged"}))


def patch_file(path, targets, dry_run):
    """Apply every target that belongs to ``path``.

    :returns: number of elements actually changed.
    """
    with open(path) as f:
        original = f.read()

    content = original
    for target in targets:
        try:
            content, action = apply_target(content, target)
        except ValueError as e:
            log(f"WARN: {target}: {e} -- skipped.", err=True)
            continue
        if action == "absent":
            log(f"WARN: {target}: no such {target.element} in {path} -- upstream renamed it?", err=True)
        elif action != "unchanged":
            log(f"{target}: {action}.")

    if content == original:
        return 0
    try:
        ET.fromstring(content)
    except ET.ParseError as e:
        log(f"ERROR: the patched {path} is not well-formed ({e}) -- nothing written.", err=True)
        return 0
    if dry_run:
        log(f"dry run: {path} would change.")
        return 1
    atomic_write(path, content)
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--ros-share",
        default=ROS_SHARE_GLOB,
        help=f"glob of the ROS share directories to patch in (default: {ROS_SHARE_GLOB})",
    )
    parser.add_argument("--dry-run", action="store_true", help="report what would change, write nothing")
    args = parser.parse_args()

    log(f"start (share: {args.ros_share}).")

    pending = [t for t in TARGETS if t.fragment is None]
    for target in pending:
        log(f"no measured value for {target} -- {target.why}; left as upstream ships it.")

    by_file = {}
    for target in TARGETS:
        if target.fragment is None:
            continue
        for share in glob.glob(args.ros_share):
            path = os.path.join(share, target.package, target.relpath)
            if os.path.isfile(path):
                by_file.setdefault(path, []).append(target)

    if not by_file:
        log(f"nothing to write: {len(pending)} of {len(TARGETS)} targets are waiting for a measurement.")
        return 0

    changed = sum(patch_file(path, targets, args.dry_run) for path, targets in sorted(by_file.items()))
    log(f"done ({changed} file(s) changed, {len(pending)} target(s) still without a value).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
