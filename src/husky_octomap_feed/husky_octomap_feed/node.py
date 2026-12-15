"""octomap_feed: the ROS node that publishes the wrist camera's depth as a throttled PointCloud2 for MoveIt's octomap.

Onboard counterpart to step 2 of the HRL obstacle architecture (the dense safety layer): through the occupancy map
monitor (``PointCloudOctomapUpdater``, see clearpath-custom-setup.py patch step 5) move_group receives a point cloud
from the wrist D435 and maintains a probabilistic voxel octree from it -- raycasts clear freed space automatically,
arbitrary shapes are captured at voxel resolution, and MoveIt masks the collision objects pushed by the workstation
(cubes, floor slab, obstacle boxes) out of the octree itself (``PlanningSceneMonitor`` ``exclude*FromOctree``).

Why a dedicated node instead of realsense ``pointcloud.enable`` / ``depth_image_proc``:

* The RealSense runs at 30 fps -- octomap insertion at 30 Hz eats the onboard computer.  Here it is throttled to
  ``rate_hz`` (default 5) and subsampled with ``stride`` (default 2): 320x240 points at 5 Hz are comfortable for the
  updater.
* ``DepthImageOctomapUpdater`` (which could consume depth directly) self-filters via OpenGL offscreen rendering --
  fragile on the headless onboard PC.  ``PointCloudOctomapUpdater`` filters geometrically (no GL) but needs a
  PointCloud2: this node delivers it.
* No extra apt package, no composition: rclpy + numpy (both present).

The cloud is published in the OPTICAL frame of the camera (frame_id/stamp of the depth message passed through); the TF
transform into ``octomap_frame`` is done by the updater itself.  QoS: publisher RELIABLE (matches both reliable and
best-effort subscribers -- so the QoS of the MoveIt updater does not concern us), subscriber SensorData (best effort,
like the camera).  The conversion itself is :mod:`husky_octomap_feed.feed`, ROS-free.

Invocation: on the robot this package's ``octomap_feed.launch.py`` (robot.yaml's ``platform.extras.launch``); the
offboard images build the package and link its executable as /usr/local/bin/octomap-feed::

    octomap-feed --ros-args -p camera_ns:=/<robot namespace>/sensors/camera_0 -p rate_hz:=5.0
"""

from __future__ import annotations

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from husky_octomap_feed.feed import depth_to_cloud


class OctomapFeed(Node):
    def __init__(self) -> None:
        super().__init__("octomap_feed")
        # The camera's absolute namespace names the three topics, or each is given itself: the node runs outside
        # the robot's namespace (octomap_feed.launch.py says why), so neither has a default.
        ns = self.declare_parameter("camera_ns", "").value.rstrip("/")
        # Driver-registered aligned depth (robot.yaml align_depth.enable): in the realsense2_camera driver this is
        # '.../image', NOT '.../image_raw' (contract profile camera.depth).
        self.depth_topic = self._topic("depth_topic", ns, "aligned_depth_to_color/image")
        self.info_topic = self._topic("info_topic", ns, "aligned_depth_to_color/camera_info")
        self.cloud_topic = self._topic("cloud_topic", ns, "octomap_points")
        self.rate_hz = float(self.declare_parameter("rate_hz", 5.0).value)
        self.stride = int(self.declare_parameter("stride", 2).value)
        # Near clip 0.3 m = the D435's own near limit (robot.yaml depth_module.min_distance, hardware around
        # 0.28 m): below it the driver delivers nothing usable anyway, so one number now stands for the near
        # end instead of two.
        #
        # CAUTION, this band is narrower than the wrist self-exclusion that used to sit here (0.35 m): the RG6
        # fingers reach ~0.15-0.25 m in front of the camera and a CARRIED payload hangs < ~0.3 m below the TCP.
        # Measured on the robot 2026-07-29, transport after the grasp was unplannable with those voxels in the
        # octree ("<octomap> vs 'Robot attached'" -- the attached-body masking of the occupancy monitor did not
        # take effect).  Whether 0.3 m still keeps them out has NOT been measured -- R50 is that measurement;
        # raise it back to 0.35 if the grasp regression returns.  Nearby REAL obstacles are covered by the
        # object box layer (workstation side, min_depth 0.15 there).
        self.min_depth = float(self.declare_parameter("min_depth", 0.3).value)
        # Far clip 2.5 m cuts BEFORE the move_group updater (robot.yaml max_range, same value) and before the
        # driver's clip_distance 3.0 -- it is the effective range of the dense layer.
        self.max_depth = float(self.declare_parameter("max_depth", 2.5).value)
        # The panel's octomap switch on the real robot: `ros2 param set /octomap_feed enabled false` stops the
        # clouds without systemctl, which the robot allows only with a sudo password.  Off, the feed publishes
        # nothing -- no empty cloud: an empty octree makes every plan slow (see _tick) -- and whoever switched it
        # off clears move_group's octree (octomap_clear.py beside up.sh).
        self.enabled = bool(self.declare_parameter("enabled", True).value)
        self.add_on_set_parameters_callback(self._on_parameters)

        self._depth = None  # last depth message (raw data)
        self._K = None
        self._published_stamp = None

        self.create_subscription(Image, self.depth_topic, self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.info_topic, self._on_info, qos_profile_sensor_data)
        # RELIABLE matches reliable AND best-effort subscribers; KEEP_LAST 2 keeps memory small.
        self._pub = self.create_publisher(
            PointCloud2, self.cloud_topic, QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        )
        self.create_timer(1.0 / max(self.rate_hz, 0.1), self._tick)
        self.get_logger().info(
            f"octomap_feed: {self.depth_topic} ─▶ {self.cloud_topic} "
            f"@ {self.rate_hz:.1f} Hz, stride {self.stride}, "
            f"z {self.min_depth:.2f}..{self.max_depth:.2f} m"
        )

    def _topic(self, parameter: str, ns: str, name: str) -> str:
        topic = self.declare_parameter(parameter, f"{ns}/{name}" if ns else "").value
        if not topic.startswith("/"):
            raise ValueError(f"{parameter} is unset: give camera_ns, the wrist camera's absolute namespace")
        return topic

    def _on_parameters(self, parameters: list) -> SetParametersResult:
        for parameter in parameters:
            if parameter.name == "enabled":
                self.enabled = bool(parameter.value)
                self.get_logger().info(f"octomap_feed: {'on' if self.enabled else 'off'}")
        return SetParametersResult(successful=True)

    def _on_depth(self, msg: Image) -> None:
        self._depth = msg

    def _on_info(self, msg: CameraInfo) -> None:
        self._K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def _tick(self) -> None:
        msg, K = self._depth, self._K
        if msg is None or K is None or not self.enabled:
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self._published_stamp:
            return  # no new image since the last tick
        enc = (msg.encoding or "").lower()
        if enc in ("16uc1", "mono16"):
            depth = np.frombuffer(msg.data, dtype=np.uint16)
        elif enc == "32fc1":
            depth = np.frombuffer(msg.data, dtype=np.float32)
        else:
            self.get_logger().warning(
                f"unknown depth encoding {msg.encoding!r} -- frame dropped", throttle_duration_sec=10.0
            )
            return
        try:
            depth = depth.reshape(msg.height, msg.width)
        except ValueError as exc:
            # The branch right above throttles a warning for the sibling case (unknown encoding); this one
            # dropped the frame without a word, so a size mismatch looked like no frames arriving at all.
            self.get_logger().warning(
                f"depth {msg.height}x{msg.width} does not match the payload -- frame dropped: {exc}",
                throttle_duration_sec=10.0,
            )
            return
        pts = depth_to_cloud(depth, K, self.stride, self.min_depth, self.max_depth)
        if not len(pts):
            # An empty cloud is not a no-op for move_group: the updater hands its (still empty) octree to the
            # planning scene, and an EMPTY octree object makes every plan slow -- measured 2026-09-22 on the MuJoCo
            # stack, 36-90 s per joint goal against 0.2-0.9 s with no octree and ~1 s with a full one, past
            # allowed_planning_time.  It also carries no rays, so skipping it clears nothing less.
            self._published_stamp = stamp
            return
        cloud = PointCloud2()
        cloud.header = msg.header  # pass the camera frame + stamp through
        cloud.height = 1
        cloud.width = len(pts)
        cloud.fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * len(pts)
        cloud.data = pts.tobytes()
        cloud.is_dense = True
        self._pub.publish(cloud)
        self._published_stamp = stamp


def main(argv=None) -> int:
    rclpy.init(args=argv)
    node = OctomapFeed()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # normal stop (Ctrl+C / systemd)
    except Exception:
        # SIGTERM shutdown race (systemd stop): rclpy's signal handler invalidates the context while spin is still
        # building a wait set ─▶ RCLError "context is not valid".  That is a normal stop -- only with a still-valid
        # context is it a real error.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
