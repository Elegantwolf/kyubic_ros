"""Bring up the KYUBIC software stack against the OceanSim simulator.

Same nodes as on the robot (localization, ZOH + wrench_planner, actuator allocation),
with the serial drivers replaced by sim_driver and the actuator's serial port disabled.
The Isaac Sim side is started separately (kyubic_oceansim.py on the host).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    log_level = LaunchConfiguration("log_level")

    actuator_config = PathJoinSubstitution(
        [FindPackageShare("actuator_rp2040_driver"), "config", "actuator_rp2040_driver.param.yaml"]
    )
    actuator = ComposableNodeContainer(
        name="actuator_container",
        namespace="driver/actuator_rp2040_driver",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package="actuator_rp2040_driver",
                plugin="driver::actuator_rp2040_driver::ActuatorRP2040",
                namespace="driver/actuator_rp2040_driver",
                name="actuator_rp2040_driver",
                parameters=[actuator_config, {"use_serial": False}],
            )
        ],
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("log_level", default_value="warn"),
            Node(package="sim_driver", executable="sim_driver", name="sim_driver", output="screen"),
            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [FindPackageShare("localization"), "launch", "localization_components.launch.py"]
                ),
                launch_arguments={"log_level": log_level}.items(),
            ),
            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [FindPackageShare("wrench_planner"), "launch", "zoh_wrench_planner.launch.py"]
                ),
                launch_arguments={"log_level": log_level}.items(),
            ),
            actuator,
        ]
    )
