"""Sensor path of the lidar: the model's driver and the self filter -- the points, raw and without the robot's body.

READ-ONLY: this launch commands nothing and may also run on the graph of the real robot.  It is all a consumer of the
points needs; navigation's ``launch/scan.launch.py`` includes it.  ``lidar_model:=`` picks the driver
(husky_lidar.models), the RS16 by default; ``pcap:=`` replays a recording and is rslidar_sdk's alone.  On the robot
clearpath-platform-extras starts it through husky_bringup with robot.yaml's ``lidar_model``; driver and filter respawn,
as that unit carries no Restart=.  Every name comes from husky_lidar.wiring
(tests/test_lidar_launch_restates_no_wiring.py).

Inside the container (``namespace`` is robot.yaml's system.ros2.namespace; without ``pcap:=`` it reads the device)::

    ros2 launch husky_lidar lidar.launch.py namespace:=$CLEARPATH_NS pcap:=/data/recordings/rs16_labor.pcap
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

from husky_launch import respawn, use_respawn_argument
from husky_lidar import SELF_FILTER_LAUNCH_PATH, blickfeld_qb2, models, rslidar, wiring


def _rslidar(model: models.LidarModel, pcap: str | None, namespace: str) -> list:
    # rslidar_sdk knows no way to override individual keys -- it reads exactly one file.  The resolved version is
    # therefore produced here, from the SAME template the robot uses as well; it lives as long as this launch.
    resolved = rslidar.write_resolved(model, namespace=namespace, pcap_path=pcap)
    driver = Node(
        package="rslidar_sdk",
        executable="rslidar_sdk_node",
        name="rslidar_sdk_node",
        namespace=namespace,
        parameters=[{"config_path": str(resolved)}],
        remappings=wiring.TF_REMAPS,
        **respawn(),
        output="screen",
    )
    return [driver, RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: resolved.unlink(missing_ok=True)))]


def _blickfeld_qb2(model: models.LidarModel, pcap: str | None, namespace: str) -> list:
    if pcap:
        raise ValueError(f"{model.name}'s driver replays no recording ({pcap}); play a rosbag of its topic instead")
    # A component and nothing else: the driver ships no executable of its own, its launch loads it into a container.
    return [
        ComposableNodeContainer(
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
    ]


#: The launch's half of husky_lidar.models.DRIVERS: how each driver is started.
DRIVERS = {"rslidar": _rslidar, "blickfeld_qb2": _blickfeld_qb2}


def _setup(context, *args, **kwargs):
    model = models.model(LaunchConfiguration("lidar_model").perform(context))
    pcap = LaunchConfiguration("pcap").perform(context) or None
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    return [
        *DRIVERS[model.driver](model, pcap, namespace),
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
                "lidar_model",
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
