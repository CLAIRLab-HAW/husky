"""The patcher that fits Clearpath's Realsense macros to the a200-0553's camera.

The D435 fixture is a COPY of ``clearpath_sensors_description``'s ``urdf/intel/d435.urdf.xacro`` as apt ships it; the
second xacro is synthetic, shaped after the same mesh line.  Both are embedded rather than read from the workspace
bundle under ``urdf/``: that bundle carries ``realsense2_description`` but not ``clearpath_sensors_description``.

What is worth testing is not that a string replace replaces a string.  It is that every Realsense URI turns
``package://`` and a foreign ``$(find ...)`` does not, that the D435 box moves onto the measured visual body and the
same origin line in the box visual next to it does not, that only the D435 mesh line changes, that a second run and
the ``.bak`` behave, and -- the one that matters most -- that an upstream that renamed a file or rewrote a line is
reported with a nonzero exit instead of crashing or passing silently.
"""

from __future__ import annotations

import difflib
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import patch_realsense as patch
import pytest

#: ``urdf/intel/d435.urdf.xacro`` verbatim down to the camera link's end, then the macro and the robot closed -- from
#: the plant-mock container's ``.bak``, the pristine apt copy with ``file://``.
D435 = """<?xml version="1.0"?>
<robot name="sensor_d435" xmlns:xacro="http://ros.org/wiki/xacro">
  <!-- Includes -->
  <xacro:include filename="$(find realsense2_description)/urdf/_usb_plug.urdf.xacro" />

  <xacro:macro name="sensor_d435" params="parent *origin name:=camera use_nominal_extrinsics:=false add_plug:=false use_mesh:=true">
    <xacro:property name="M_PI" value="3.1415926535897931" />

    <!-- The following values are approximate, and the camera node
     publishing TF values with actual calibrated camera extrinsic values -->
    <xacro:property name="d435_cam_depth_to_infra1_offset" value="0.0"/>
    <xacro:property name="d435_cam_depth_to_infra2_offset" value="-0.050"/>
    <xacro:property name="d435_cam_depth_to_color_offset" value="0.015"/>

    <!-- The following values model the aluminum peripherial case for the
  	D435 camera, with the camera joint represented by the actual
  	peripherial camera tripod mount -->
    <xacro:property name="d435_cam_width" value="0.090"/>
    <xacro:property name="d435_cam_height" value="0.025"/>
    <xacro:property name="d435_cam_depth" value="0.02505"/>
    <xacro:property name="d435_cam_mount_from_center_offset" value="0.0149"/>
    <!-- glass cover is 0.1 mm inwards from front aluminium plate -->
    <xacro:property name="d435_glass_to_front" value="0.1e-3"/>
    <!-- see datasheet Revision 007, Fig. 4-4 page 65 -->
    <xacro:property name="d435_zero_depth_to_glass" value="4.2e-3"/>
    <!-- convenience precomputation to avoid clutter-->
    <xacro:property name="d435_mesh_x_offset" value="${d435_cam_mount_from_center_offset-d435_glass_to_front-d435_zero_depth_to_glass}"/>

    <!-- The following offset is relative the the physical D435 camera peripherial
  	camera tripod mount -->
    <xacro:property name="d435_cam_depth_px" value="${d435_cam_mount_from_center_offset}"/>
    <xacro:property name="d435_cam_depth_py" value="0.0175"/>
    <xacro:property name="d435_cam_depth_pz" value="${d435_cam_height/2}"/>

    <!-- camera body, with origin at bottom screw mount -->
    <joint name="${name}_joint" type="fixed">
      <xacro:insert_block name="origin" />
      <parent link="${parent}"/>
      <child link="${name}_bottom_screw_frame" />
    </joint>
    <link name="${name}_bottom_screw_frame"/>

    <joint name="${name}_link_joint" type="fixed">
      <origin xyz="${d435_mesh_x_offset} ${d435_cam_depth_py} ${d435_cam_depth_pz}" rpy="0 0 0"/>
      <parent link="${name}_bottom_screw_frame"/>
      <child link="${name}_link" />
    </joint>

    <link name="${name}_link">
      <visual>
        <xacro:if value="${use_mesh}">
          <!-- the mesh origin is at front plate in between the two infrared camera axes -->
          <origin xyz="${d435_zero_depth_to_glass + d435_glass_to_front} ${-d435_cam_depth_py} 0" rpy="${M_PI/2} 0 ${M_PI/2}"/>
          <geometry>
            <mesh filename="file://$(find realsense2_description)/meshes/d435.dae" />
          </geometry>
        </xacro:if>
        <xacro:unless value="${use_mesh}">
          <origin xyz="0 ${-d435_cam_depth_py} 0" rpy="0 0 0"/>
          <geometry>
            <box size="${d435_cam_depth} ${d435_cam_width} ${d435_cam_height}"/>
          </geometry>
          <material name="clearpath_aluminum"/>
        </xacro:unless>
      </visual>
      <collision>
        <origin xyz="0 ${-d435_cam_depth_py} 0" rpy="0 0 0"/>
        <geometry>
          <box size="${d435_cam_depth} ${d435_cam_width} ${d435_cam_height}"/>
        </geometry>
      </collision>
      <inertial>
        <!-- The following are not reliable values, and should not be used for modeling -->
        <mass value="0.072" />
        <origin xyz="0 0 0" />
        <inertia ixx="0.003881243" ixy="0.0" ixz="0.0" iyy="0.000498940" iyz="0.0" izz="0.003879257" />
      </inertial>
    </link>
  </xacro:macro>
</robot>
"""  # noqa: E501


#: Another Realsense macro of the package, reduced to its mesh line.
OTHER = """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:macro name="sensor_d415" params="name parent *origin">
    <link name="${name}_link">
      <visual>
        <geometry>
          <mesh filename="file://$(find realsense2_description)/meshes/d415.stl"/>
        </geometry>
      </visual>
      <collision>
        <geometry><box size="0.02 0.099 0.023"/></geometry>
      </collision>
    </link>
  </xacro:macro>
</robot>
"""

#: The D435's visual body in ``camera_0_link`` [m], measured on both meshes its visual takes (Realsense's and
#: husky_extras_description's ``d435.dae`` through the visual origin): front glass and back face along x.
D435_VISUAL_X_M = (-0.02075, 0.0043)


@pytest.fixture()
def share(tmp_path):
    """A fake ``/opt/ros/<distro>/share`` with the D435 macro and one other Realsense macro; yields the glob and the
    package's directory."""
    package = tmp_path / "jazzy" / "share" / patch.PACKAGE
    camera = package / patch.D435_REL
    camera.parent.mkdir(parents=True)
    camera.write_text(D435)
    camera.with_name("d415.urdf.xacro").write_text(OTHER)
    return str(tmp_path / "*" / "share"), package


def _files(package: Path) -> dict[Path, str]:
    """Every file the patcher targets in ``package``, mapped to its stock text."""
    camera = package / patch.D435_REL
    return {camera: D435, camera.with_name("d415.urdf.xacro"): OTHER}


def _uri(text: str) -> str:
    return patch.patch_uri_text(text)[0]


def _camera_mesh(text: str) -> str:
    return ET.fromstring(text).find(".//link/visual/{*}if/geometry/mesh").get("filename")


def _changed_lines(before: str, after: str) -> list[str]:
    """The ``-``/``+`` lines of a zero-context diff, prefix kept."""
    return [
        line
        for line in difflib.unified_diff(before.splitlines(), after.splitlines(), n=0, lineterm="")
        if line.startswith(("+", "-")) and not line.startswith(("+++", "---"))
    ]


def _d435_properties(text: str) -> dict[str, float]:
    """The macro's numeric ``xacro:property`` values, as xacro would substitute them."""
    values = {}
    for prop in ET.fromstring(text).iter("{http://ros.org/wiki/xacro}property"):
        try:
            values[prop.get("name")] = float(prop.get("value"))
        except ValueError:
            pass
    return values


def _d435_collision_x_m(text: str) -> tuple[float, float]:
    """The collision box's extent along x in the camera link, its xacro expressions evaluated."""
    link = ET.fromstring(text).find(".//link[@name='${name}_link']")
    first = re.compile(r"\$\{[^}]*\}|\S+")  # an expression may hold blanks: ${a + b}
    x_expr = first.match(link.find("collision/origin").get("xyz")).group()
    depth_expr = first.match(link.find("collision/geometry/box").get("size")).group()
    env = _d435_properties(text)
    x, depth = (eval(e[2:-1] if e.startswith("${") else e, {}, env) for e in (x_expr, depth_expr))  # noqa: S307
    return x - depth / 2, x + depth / 2


# ---- the mesh URIs --------------------------------------------------------------------------------------------


def test_every_realsense_uri_turns_package(share):
    """The D435's line ends on the colored mesh instead, which is why only the other macro keeps Realsense's."""
    glob_, package = share
    assert patch.main([f"--ros-share={glob_}"]) == 0
    assert not any(patch.MESH_URI_OLD in path.read_text() for path in _files(package))
    assert patch.MESH_URI_NEW in (package / patch.D435_REL).with_name("d415.urdf.xacro").read_text()


def test_the_uri_swap_changes_only_the_mesh_line():
    out, status = patch.patch_uri_text(OTHER)
    assert status == "changed"
    assert len(_changed_lines(OTHER, out)) == 2


def test_it_leaves_a_foreign_find_alone():
    """``$(find rg6_description)`` is the gripper's: the anchor carries the package name, not just the scheme."""
    foreign = OTHER.replace("realsense2_description)/meshes/d415.stl", "rg6_description)/meshes/hand.dae")
    assert patch.patch_uri_text(foreign) == (foreign, "clean")


# ---- the D435 -------------------------------------------------------------------------------------------------


def test_the_d435_visual_takes_the_colored_mesh(share):
    glob_, package = share
    assert patch.main([f"--ros-share={glob_}"]) == 0
    text = (package / patch.D435_REL).read_text()
    assert _camera_mesh(text) == "package://husky_extras_description/meshes/d435.dae"
    assert patch.MARKER in text


def test_only_the_d435_mesh_changes():
    """The visual origin, the box of the ``use_mesh:=false`` branch, the collision and the inertial stay: the marker
    and the mesh line in, one mesh line out."""
    stock = _uri(D435)
    out, status = patch.patch_d435_text(stock)
    assert status == "changed"
    assert [line[1:].strip() for line in _changed_lines(stock, out)] == [
        patch.D435_MESH_OLD,
        patch.MARKER,
        patch.D435_MESH_NEW,
    ]
    assert 'rpy="${M_PI/2} 0 ${M_PI/2}"/>' in out


def test_the_d435_collision_box_encloses_the_measured_visual_body(share):
    """Upstream's box is centered on the link, 8.2 mm ahead of the camera; patched, it spans the visual's x."""
    glob_, package = share
    assert _d435_collision_x_m(D435) == pytest.approx((-0.012525, 0.012525))
    assert patch.main([f"--ros-share={glob_}"]) == 0
    assert _d435_collision_x_m((package / patch.D435_REL).read_text()) == pytest.approx(D435_VISUAL_X_M, abs=1e-5)


def test_only_the_d435_collision_origin_changes():
    """The box visual of the ``use_mesh:=false`` branch carries the same origin line and keeps it: the marker and the
    collision origin in, one origin out."""
    out, status = patch.patch_d435_collision_text(D435)
    assert status == "changed"
    assert [line[1:].strip() for line in _changed_lines(D435, out)] == [
        patch.D435_COLLISION_ORIGIN_OLD,
        patch.MARKER,
        patch.D435_COLLISION_ORIGIN_NEW,
    ]
    assert out.count(patch.D435_COLLISION_ORIGIN_OLD) == 1
    unless = ET.fromstring(out).find(".//link/visual/{http://ros.org/wiki/xacro}unless/origin")
    assert unless.get("xyz") == "0 ${-d435_cam_depth_py} 0"


def test_the_two_d435_edits_do_not_depend_on_their_order():
    stock = _uri(D435)
    mesh_first = patch.patch_d435_collision_text(patch.patch_d435_text(stock)[0])
    box_first = patch.patch_d435_text(patch.patch_d435_collision_text(stock)[0])
    assert mesh_first == box_first
    assert mesh_first[1] == "changed"


def test_a_rewritten_d435_mesh_is_reported_and_the_rest_still_patched(share, capsys):
    """Upstream pointing the camera at another mesh: that edit fails loudly, the URI and the box hold."""
    glob_, package = share
    camera = package / patch.D435_REL
    rewritten = D435.replace("meshes/d435.dae", "meshes/d435_v2.dae")
    camera.write_text(rewritten)
    assert patch.main([f"--ros-share={glob_}"]) == 1
    assert "0 D435 visual mesh(es)" in capsys.readouterr().err
    assert camera.read_text() == patch.patch_d435_collision_text(_uri(rewritten))[0]


def test_a_rewritten_d435_collision_origin_is_reported_and_the_mesh_still_swapped(share, capsys):
    """Upstream moving the box itself: that edit fails loudly, the mesh swap in the same file holds."""
    glob_, package = share
    camera = package / patch.D435_REL
    moved = '<collision>\n        <origin xyz="-0.008 ${-d435_cam_depth_py} 0" rpy="0 0 0"/>'
    camera.write_text(D435.replace('<collision>\n        <origin xyz="0 ${-d435_cam_depth_py} 0" rpy="0 0 0"/>', moved))
    assert patch.main([f"--ros-share={glob_}"]) == 1
    assert "0 D435 collision origin(s)" in capsys.readouterr().err
    text = camera.read_text()
    assert moved in text
    assert _camera_mesh(text) == patch.D435_MESH_NEW.split('"')[1]


def test_a_missing_d435_macro_is_reported_and_the_rest_still_patched(share, capsys):
    glob_, package = share
    (package / patch.D435_REL).unlink()
    assert patch.main([f"--ros-share={glob_}"]) == 1
    assert "no d435.urdf.xacro" in capsys.readouterr().err
    assert patch.MESH_URI_NEW in (package / patch.D435_REL).with_name("d415.urdf.xacro").read_text()


# ---- runs, backups and failures ----------------------------------------------------------------------------------


def test_a_second_run_changes_nothing(share, capsys):
    """The steady state on the robot: the boot service re-runs every boot and finds its own work done."""
    glob_, package = share
    patch.main([f"--ros-share={glob_}"])
    once = {path: path.read_text() for path in _files(package)}
    capsys.readouterr()
    assert patch.main([f"--ros-share={glob_}"]) == 0
    assert {path: path.read_text() for path in _files(package)} == once
    assert "WARN" not in capsys.readouterr().err


def test_the_backup_keeps_the_pristine_apt_copy(share):
    """Taken once, so a second run cannot overwrite the untouched copy with an already-patched one."""
    glob_, package = share
    patch.main([f"--ros-share={glob_}"])
    patch.main([f"--ros-share={glob_}"])
    for path, stock in _files(package).items():
        assert path.with_name(path.name + ".bak").read_text() == stock


def test_the_backup_is_not_itself_a_patch_target(share):
    """``*.urdf.xacro`` must not match ``*.urdf.xacro.bak``, or the backup is patched along with the file."""
    glob_, package = share
    patch.main([f"--ros-share={glob_}"])
    patch.main([f"--ros-share={glob_}"])
    camera = package / patch.D435_REL
    assert patch.MESH_URI_OLD in camera.with_name(camera.name + ".bak").read_text()


def test_the_dry_run_writes_nothing(share):
    glob_, package = share
    assert patch.main([f"--ros-share={glob_}", "--dry-run"]) == 0
    for path, stock in _files(package).items():
        assert path.read_text() == stock
        assert not path.with_name(path.name + ".bak").exists()


def test_a_missing_package_fails_loudly(tmp_path, capsys):
    """The nonzero exit fails the offboard image build; the boot service only logs it."""
    assert patch.main([f"--ros-share={tmp_path}/*/share"]) == 1
    assert "WARN" in capsys.readouterr().err


def test_a_failed_rewrite_shows_in_the_exit_code(share, monkeypatch, capsys):
    """A write failure must not hide behind the steady-state line: exit nonzero, and the summary names the file."""
    glob_, package = share

    def refuse(path, content):
        raise OSError("read-only file system")

    monkeypatch.setattr(patch, "atomic_write", refuse)
    assert patch.main([f"--ros-share={glob_}"]) == 1
    assert "d415.urdf.xacro" in capsys.readouterr().err
    assert (package / patch.D435_REL).read_text() == D435


def test_a_failed_backup_does_not_stop_the_rewrite(share, monkeypatch, capsys):
    """The fix outranks the undo record: without the .bak the diff is gone, with file:// the camera model is."""
    glob_, package = share

    def refuse(src, dst):
        raise OSError("no space left on device")

    monkeypatch.setattr(patch.shutil, "copy2", refuse)
    assert patch.main([f"--ros-share={glob_}"]) == 0
    assert "no backup" in capsys.readouterr().err
    assert patch.D435_MESH_NEW in (package / patch.D435_REL).read_text()


# ---- one implementation, on this side too ---------------------------------------------------------------------


def test_the_boot_service_delegates_instead_of_restating_the_swap():
    """The counterpart to ``test_mesh_uri_single_source.py`` in offboard, which guards the container's half."""
    boot = Path(__file__).resolve().parents[1] / "scripts" / "boot_patches.py"
    code = "\n".join(line for line in boot.read_text().splitlines() if not line.lstrip().startswith("#"))
    restated = sorted(t for t in (patch.MESH_URI_OLD, patch.MESH_URI_NEW) if t in code)
    assert not restated, f"boot_patches states the mesh URI swap itself again: {restated}"
    assert "realsense-patch" in code, "the boot service no longer calls the patcher -- step 2 does nothing."
