"""octomap_feed: the ROS node that publishes the wrist camera's depth as a throttled PointCloud2 for MoveIt's octomap.

move_group's ``PointCloudOctomapUpdater`` builds its voxel octree from this cloud, published in the camera's optical
frame at ``rate_hz`` and subsampled by ``stride``; the conversion is :mod:`husky_octomap_feed.feed`, ROS-free.  Why a
node of its own rather than the RealSense driver's cloud stands in the package README.  On the robot
``octomap_feed.launch.py`` starts it (included by husky_bringup's ``bringup.launch.py``); the offboard images link it as
/usr/local/bin/octomap-feed::

    octomap-feed --ros-args -p camera_ns:=/<robot namespace>/sensors/camera_0 -p rate_hz:=5.0
"""

from __future__ import annotations

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from husky_octomap_feed.feed import decode_depth, depth_to_cloud

#: Startup-only parameters: the subscriptions and the timer are built from them once.
READ_ONLY = ParameterDescriptor(read_only=True)


class OctomapFeed(Node):
    def __init__(self) -> None:
        super().__init__("octomap_feed")
        # The camera's absolute namespace names the three topics, or each is given itself: the node runs outside
        # the robot's namespace (octomap_feed.launch.py says why), so neither has a default.
        ns = self.declare_parameter("camera_ns", "", READ_ONLY).value.rstrip("/")
        # Driver-registered aligned depth (robot.yaml align_depth.enable): in the realsense2_camera driver this is
        # '.../image', NOT '.../image_raw' (contract profile camera.depth).
        self.depth_topic = self._topic("depth_topic", ns, "aligned_depth_to_color/image")
        self.info_topic = self._topic("info_topic", ns, "aligned_depth_to_color/camera_info")
        self.cloud_topic = self._topic("cloud_topic", ns, "octomap_points")
        self.rate_hz = float(self.declare_parameter("rate_hz", 5.0, READ_ONLY).value)
        self.stride = int(self.declare_parameter("stride", 2).value)
        # Near clip 0.3 m, the D435's own near limit (robot.yaml depth_module.min_distance).  The RG6 fingers and a
        # carried payload sit closer than 0.35 m; as voxels they make the transport after a grasp unplannable, so if
        # they show up in the octree, this goes back to 0.35 m (R50).
        self.min_depth = float(self.declare_parameter("min_depth", 0.3).value)
        # Far clip 2.5 m cuts BEFORE the move_group updater (robot.yaml max_range, same value) and before the
        # driver's clip_distance 3.0 -- it is the effective range of the dense layer.
        self.max_depth = float(self.declare_parameter("max_depth", 2.5).value)
        # The panel's octomap switch: a parameter, since the robot allows systemctl only with a sudo password.  Off,
        # the feed publishes nothing, not an empty cloud (see _tick), and whoever switched it off clears
        # move_group's octree.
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
        topic = self.declare_parameter(parameter, f"{ns}/{name}" if ns else "", READ_ONLY).value
        if not topic.startswith("/"):
            raise ValueError(f"{parameter} is unset: give camera_ns, the wrist camera's absolute namespace")
        return topic

    def _on_parameters(self, parameters: list) -> SetParametersResult:
        """Apply what the timer reads each tick; the topics and the rate are read-only, fixed at startup."""
        for parameter in parameters:
            if parameter.name == "enabled":
                self.enabled = bool(parameter.value)
                self.get_logger().info(f"octomap_feed: {'on' if self.enabled else 'off'}")
            elif parameter.name == "stride":
                self.stride = int(parameter.value)
            elif parameter.name == "min_depth":
                self.min_depth = float(parameter.value)
            elif parameter.name == "max_depth":
                self.max_depth = float(parameter.value)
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
        try:
            depth = decode_depth(bytes(msg.data), msg.height, msg.width, msg.step, msg.encoding, msg.is_bigendian)
        except ValueError as exc:
            # Said: a silently dropped frame looks like no frames arriving at all.
            self.get_logger().warning(f"{exc} -- frame dropped", throttle_duration_sec=10.0)
            return
        pts = depth_to_cloud(depth, K, self.stride, self.min_depth, self.max_depth)
        if not len(pts):
            # Not published: an empty octree in the planning scene makes every plan slow (36-90 s per joint goal
            # against about 1 s), and an empty cloud carries no rays, so skipping it clears nothing less.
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
