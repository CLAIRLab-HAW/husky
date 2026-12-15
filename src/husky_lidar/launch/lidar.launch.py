"""Sensor path of the lidar: the model's driver and the self filter -- the points, raw and without the robot's body.

READ-ONLY.  This launch commands nothing and may therefore also run on the graph of the real robot.  It is all a
consumer of the points needs, perception as much as navigation; navigation's ``launch/scan.launch.py`` includes it
and derives its 2D scan on top.

Invocation inside the container (``namespace`` is the robot's, robot.yaml's system.ros2.namespace):
    ros2 launch husky_lidar lidar.launch.py namespace:=$CLEARPATH_NS \
        pcap:=/data/recordings/rs16_labor.pcap     # mock
    ros2 launch husky_lidar lidar.launch.py namespace:=$CLEARPATH_NS
                                                   # device (no pcap arg)

``model:=`` picks the driver (husky_lidar.models): rslidar_sdk for the RS16, Blickfeld's driver for the Qb2; without
it, the RS16, whose recording the container replays.  ``pcap:=`` is rslidar_sdk's alone -- the Qb2's driver replays
nothing.  On the robot Clearpath's clearpath-platform-extras service starts this, through husky_bringup, with
robot.yaml's ``lidar_model``.  Driver and filter respawn: that service's unit carries no Restart=.

Every name comes from husky_lidar.wiring, none is stated here (tests/test_lidar_launch_restates_no_wiring.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

from husky_launch import respawn, use_respawn_argument
from husky_lidar import SELF_FILTER_LAUNCH_PATH, blickfeld_qb2, models, rslidar, wiring


def _rslidar(model: models.LidarModel, pcap: str | None, namespace: str) -> Node:
    # rslidar_sdk knows no way to override individual keys -- it reads exactly one file.  The resolved version is
    # therefore produced here, from the SAME template the robot uses as well.
    resolved = rslidar.write_resolved(
        f"/tmp/rslidar_{model.name}_resolved.yaml", model, namespace=namespace, pcap_path=pcap
    )
    return Node(
        package="rslidar_sdk",
        executable="rslidar_sdk_node",
        name="rslidar_sdk_node",
        namespace=namespace,
        parameters=[{"config_path": str(resolved)}],
        remappings=wiring.TF_REMAPS,
        **respawn(),
        output="screen",
    )


def _blickfeld_qb2(model: models.LidarModel, pcap: str | None, namespace: str) -> Node:
    if pcap:
        raise ValueError(f"{model.name}'s driver replays no recording ({pcap}); play a rosbag of its topic instead")
    # A component and nothing else: the driver ships no executable of its own, its launch loads it into a container.
    return ComposableNodeContainer(
        name="blickfeld_qb2_container",
        namespace=namespace,
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package=blickfeld_qb2.PACKAGE,
                plugin=blickfeld_qb2.PLUGIN,
                name="blickfeld_qb2_driver",
                namespace=namespace,
                parameters=[blickfeld_qb2.parameters(model, namespace)],
            )
        ],
        **respawn(),
        output="screen",
    )


#: The launch's half of husky_lidar.models.DRIVERS: how each driver is started.
DRIVERS = {"rslidar": _rslidar, "blickfeld_qb2": _blickfeld_qb2}


def _setup(context, *args, **kwargs):
    model = models.model(LaunchConfiguration("model").perform(context))
    pcap = LaunchConfiguration("pcap").perform(context) or None
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    return [
        DRIVERS[model.driver](model, pcap, namespace),
        # The points without the robot's own body (the arch beside the sensor, the arm reaching out): what navigation's
        # scan and costmaps read.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(SELF_FILTER_LAUNCH_PATH)),
            launch_arguments={"namespace": namespace}.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                description="the robot's namespace, robot.yaml's system.ros2.namespace",
            ),
            use_respawn_argument(),
            DeclareLaunchArgument(
                "model",
                default_value=models.DEFAULT_MODEL,
                choices=sorted(models.MODELS),
                description="the lidar model (husky_lidar.models), robot.yaml's lidar_model on the robot",
            ),
            DeclareLaunchArgument(
                "pcap",
                default_value="",
                description="an rslidar_sdk recording of that model. Empty = the device.",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
