"""Pi bring-up for physical RPLIDAR C1 + OAK-D-Lite FF only.

Publishes the stable contract from docs/hardware/sensor-topic-contract-el.md.
No perception model, motor node, Gazebo bridge, or serial Mega owner is started.
"""

from ament_index_python.packages import get_package_share_directory
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


STABLE_LIDAR_DEVICE = (
    "/dev/serial/by-id/"
    "usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_"
    "3c21860b3b70f01184b98a301045c30f-if00-port0"
)


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("tennis_robot")
    lidar_config = package_share + "/config/hardware_lidar.yaml"
    oak_config = package_share + "/config/hardware_oak_d_lite.yaml"
    robot_root = os.getenv("TENNIS_ROBOT_ROOT", os.getcwd())
    sensor_file = os.getenv(
        "ROBOT_SENSOR_FILE", os.path.join(robot_root, "runtime", "robot_sensors.json")
    )

    lidar = Node(
        package="sllidar_ros2",
        executable="sllidar_node",
        name="sllidar_node",
        output="screen",
        sigterm_timeout="10",
        parameters=[
            lidar_config,
            {
                "serial_port": LaunchConfiguration("lidar_serial_port"),
                "use_sim_time": False,
            },
        ],
        remappings=[("scan", "/scan")],
    )
    oak = Node(
        package="depthai_ros_driver",
        executable="camera_node",
        name="oak",
        output="screen",
        parameters=[oak_config],
    )
    adapter = Node(
        package="tennis_robot",
        executable="physical_sensor_adapter_node",
        name="physical_sensor_adapter",
        output="screen",
        parameters=[{"camera_frame_id": "camera_link", "use_sim_time": False}],
    )
    snapshot = Node(
        package="tennis_robot",
        executable="sensor_snapshot_node",
        name="sensor_snapshot_node",
        output="screen",
        parameters=[{"use_sim_time": False}],
        condition=IfCondition(LaunchConfiguration("start_sensor_snapshot")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "lidar_serial_port",
                default_value=STABLE_LIDAR_DEVICE,
                description="Stable CP2102N by-id path for the RPLIDAR C1",
            ),
            DeclareLaunchArgument(
                "start_sensor_snapshot",
                default_value="true",
                description="Run the low-rate web sensor snapshot node",
            ),
            SetEnvironmentVariable("SENSOR_SNAPSHOT_SOURCE", "physical"),
            SetEnvironmentVariable("SENSOR_SNAPSHOT_MODE", "local"),
            SetEnvironmentVariable("ROBOT_SENSOR_FILE", sensor_file),
            lidar,
            oak,
            adapter,
            snapshot,
        ]
    )
