"""The octomap feed's depth image to point cloud, beyond what ``--selftest`` asserts."""

from __future__ import annotations

import re
from pathlib import Path

import numpy as np
import pytest
from husky_octomap_feed.feed import decode_depth, depth_to_cloud, selftest

#: A 4x6 camera with its principal point on pixel (u 2, v 1) and different focal lengths, so x and y cannot swap.
K = np.array([[2.0, 0.0, 2.0], [0.0, 4.0, 1.0], [0.0, 0.0, 1.0]])


def test_selftest_passes():
    assert selftest() == 0


def test_each_pixel_lands_on_its_ray_in_the_optical_frame():
    depth = np.zeros((4, 6), dtype=np.float32)
    depth[1, 2] = 1.0  # the principal point: on the optical axis
    depth[3, 5] = 2.0  # right of and below it: x and y positive
    cloud = depth_to_cloud(depth, K, stride=1)
    assert cloud.dtype == np.float32
    assert cloud.tolist() == [[0.0, 0.0, 1.0], [(5 - 2) / 2.0 * 2.0, (3 - 1) / 4.0 * 2.0, 2.0]]


def test_the_band_is_open_at_both_ends_and_invalid_depths_drop():
    depth = np.array([[0.15, 0.16, 2.49, 2.5, np.nan, np.inf]], dtype=np.float32)
    cloud = depth_to_cloud(depth, np.eye(3), stride=1, min_depth=0.15, max_depth=2.5)
    assert cloud[:, 2] == pytest.approx([0.16, 2.49])


def test_millimeters_arrive_as_meters():
    depth = np.full((4, 6), 1234, dtype=np.uint16)
    assert depth_to_cloud(depth, K, stride=1)[:, 2] == pytest.approx(np.full(24, 1.234))


@pytest.mark.parametrize(("stride", "points"), [(2, 6), (3, 4), (0, 24), (-1, 24)])
def test_the_stride_keeps_every_nth_row_and_column_and_never_less_than_every_one(stride, points):
    assert len(depth_to_cloud(np.ones((4, 6), dtype=np.float32), K, stride=stride)) == points


@pytest.mark.parametrize(
    ("depth", "k"),
    [
        (np.zeros((4, 6), dtype=np.float32), K),  # nothing in the band
        (np.ones((4, 6), dtype=np.float32), np.zeros((3, 3))),  # no camera_info intrinsics yet
    ],
)
def test_nothing_usable_gives_an_empty_cloud_of_the_right_shape(depth, k):
    cloud = depth_to_cloud(depth, k)
    assert cloud.shape == (0, 3) and cloud.dtype == np.float32


def test_the_launch_starts_the_executable_setup_py_installs():
    """``ros2 launch`` resolves ``executable`` in lib/husky_octomap_feed, where setup.cfg puts the console scripts."""
    package = Path(__file__).resolve().parents[2] / "src" / "husky_octomap_feed"
    entry = re.search(r'"(\w+) = husky_octomap_feed\.node:main"', (package / "setup.py").read_text(encoding="utf-8"))
    assert entry, "setup.py declares no console script for husky_octomap_feed.node:main"
    launch = (package / "launch" / "octomap_feed.launch.py").read_text(encoding="utf-8")
    assert f'executable="{entry.group(1)}"' in launch


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
@pytest.mark.parametrize("index", [(0, 0), (1, 1), (0, 2), (1, 2)])
def test_nonfinite_intrinsics_give_no_points(bad, index):
    k = np.array([[140.0, 0.0, 2.0], [0.0, 140.0, 2.0], [0.0, 0.0, 1.0]])
    k[index] = bad
    assert depth_to_cloud(np.full((4, 4), 1.0, dtype=np.float32), k, stride=1).shape == (0, 3)


def test_padded_rows_and_either_byte_order_decode_alike():
    depth = np.arange(6, dtype=np.uint16).reshape(2, 3) + 1000
    padded = b"".join(row.astype("<u2").tobytes() + b"\xff\xff" for row in depth)
    assert np.array_equal(decode_depth(padded, 2, 3, 8, "16UC1", False), depth)
    swapped = b"".join(row.astype(">u2").tobytes() + b"\x00\x00" for row in depth)
    assert np.array_equal(decode_depth(swapped, 2, 3, 8, "16UC1", True), depth)
    meters = np.array([[0.5, 1.5]], dtype=np.float32)
    assert np.array_equal(decode_depth(meters.astype(">f4").tobytes(), 1, 2, 8, "32FC1", True), meters)


@pytest.mark.parametrize(
    ("data", "height", "width", "step", "encoding"),
    [(b"\x00" * 10, 2, 3, 6, "16UC1"), (b"\x00" * 12, 2, 3, 4, "16UC1"), (b"\x00" * 12, 2, 3, 6, "rgb8")],
    ids=["short payload", "step below a row", "unknown encoding"],
)
def test_a_malformed_frame_is_refused_and_the_next_good_one_decodes(data, height, width, step, encoding):
    with pytest.raises(ValueError):
        decode_depth(data, height, width, step, encoding, False)
    assert decode_depth(b"\x01\x00" * 6, 2, 3, 6, "16UC1", False).tolist() == [[1, 1, 1], [1, 1, 1]]
