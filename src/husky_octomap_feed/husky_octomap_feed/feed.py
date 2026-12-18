"""The octomap feed's conversion: a depth image to a point cloud in the camera's optical frame, ROS-free.

:mod:`husky_octomap_feed.node` is the ROS node that publishes it; this module stays importable without ROS, so the tests
and the self-test run on the workstation::

    python3 feed.py --selftest
"""

from __future__ import annotations

import numpy as np

#: The depth encodings the feed reads, by their sensor_msgs name: the element type, little-endian.
DEPTH_ENCODINGS = {"16uc1": np.dtype("<u2"), "mono16": np.dtype("<u2"), "32fc1": np.dtype("<f4")}


def decode_depth(data: bytes, height: int, width: int, step: int, encoding: str, is_bigendian: bool) -> np.ndarray:
    """A sensor_msgs/Image's payload ─▶ (height, width) array, honoring its row ``step`` and byte order.

    :raises ValueError: on an unknown encoding, or a payload that does not hold ``height`` rows of ``step`` bytes.
    """
    dtype = DEPTH_ENCODINGS.get((encoding or "").lower())
    if dtype is None:
        raise ValueError(f"unknown depth encoding {encoding!r}")
    if is_bigendian:
        dtype = dtype.newbyteorder(">")
    if height < 0 or width < 0 or step < width * dtype.itemsize or len(data) < height * step:
        raise ValueError(f"depth {height}x{width}, step {step}, does not match the {len(data)} byte payload")
    rows = np.frombuffer(data, dtype=np.uint8, count=height * step).reshape(height, step)
    return rows[:, : width * dtype.itemsize].copy().view(dtype).astype(dtype.newbyteorder("="))


def depth_to_cloud(
    depth: np.ndarray, K: np.ndarray, stride: int = 2, min_depth: float = 0.15, max_depth: float = 2.5
) -> np.ndarray:
    """Depth image ─▶ (N, 3) float32 points in the OPTICAL camera frame.

    ROS optical convention (REP 103): x right, y down, z forward -- ``x = (u-cx)/fx * z``, ``y = (v-cy)/fy * z``.
    ``depth`` in meters (float) or millimeters (uint16, converted).  Invalid pixels and those outside ``[min_depth,
    max_depth]`` are dropped.
    """
    if depth.dtype == np.uint16:
        depth = depth.astype(np.float32) / 1000.0
    h, w = depth.shape[:2]
    stride = max(1, int(stride))
    vs, us = np.mgrid[0:h:stride, 0:w:stride]
    z = depth[vs, us].astype(np.float32).ravel()
    us = us.ravel().astype(np.float32)
    vs = vs.ravel().astype(np.float32)
    ok = np.isfinite(z) & (z > float(min_depth)) & (z < float(max_depth))
    if not np.any(ok):
        return np.empty((0, 3), dtype=np.float32)
    z, us, vs = z[ok], us[ok], vs[ok]
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    if not np.all(np.isfinite((fx, fy, cx, cy))) or fx <= 0.0 or fy <= 0.0:
        return np.empty((0, 3), dtype=np.float32)
    return np.stack([(us - cx) / fx * z, (vs - cy) / fy * z, z], axis=1).astype(np.float32)


def selftest() -> int:
    """Numpy-only sanity check of the conversion."""
    h, w = 120, 160
    K = np.array([[140.0, 0.0, w / 2.0], [0.0, 140.0, h / 2.0], [0.0, 0.0, 1.0]])
    depth = np.full((h, w), 1.2, dtype=np.float32)
    depth[40:60, 60:100] = 0.8  # an "object" closer to the camera
    depth[0:5, :] = 0.0  # invalid rows

    pts = depth_to_cloud(depth, K, stride=2, min_depth=0.15, max_depth=2.5)
    assert pts.dtype == np.float32 and pts.shape[1] == 3, "shape/dtype"
    assert len(pts) > 0.9 * (h / 2) * (w / 2) - (5 * w / 4), "too many points dropped"
    assert np.all(pts[:, 2] > 0.15) and np.all(pts[:, 2] < 2.5), "z-Band"
    # The principal point pixel must land on the optical axis (x=y=0, z=depth).
    full_cloud = depth_to_cloud(depth, K, stride=1)
    center = full_cloud[np.argmin(np.abs(full_cloud[:, :2]).sum(axis=1))]
    assert abs(center[0]) < 1e-3 and abs(center[1]) < 1e-3, "principal point"
    # The mm input (uint16) must scale identically.
    mm = (depth * 1000.0).astype(np.uint16)
    pts_mm = depth_to_cloud(mm, K, stride=2)
    assert len(pts_mm) == len(pts), "mm/uint16 path"
    assert np.allclose(pts_mm[:, 2], pts[:, 2], atol=1e-3), "mm scaling"
    print(f"octomap_feed selftest: OK ({len(pts)} points, z {pts[:, 2].min():.2f}..{pts[:, 2].max():.2f} m)")
    return 0


def main(argv=None) -> int:
    """The self-test, numpy only; ``argv`` is accepted for the ``--selftest`` the docs spell and otherwise ignored."""
    return selftest()


if __name__ == "__main__":
    raise SystemExit(main())
