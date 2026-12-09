"""Bring up the KYUBIC software stack against the OceanSim simulator.

Same nodes as on the robot (localization, ZOH + wrench_planner, actuator allocation),
with the serial drivers replaced by sim_driver and the actuator's serial port disabled.
The Isaac Sim side is started separately (kyubic_oceansim.py on the host).

use_sim_time:=true   every node follows /clock published by the simulator (kyubic_oceansim.py
                     --clock sim), so results do not depend on the simulator keeping real time.

controller:=current   the team code as it is now (default)
controller:=2025_07   controller configuration of the 2025-07 Iwakuni field trials, for comparison
                      with those bags: depth odometry = 16-sample SMA on position
                      (depth_odometry_2025_07 node) and the 2025-07 P-PID gain file (z offset 8.0).
                      Everything else (allocation, P-PID gains, localization fusion) was identical.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

JULY_DEPTH_TOPIC = "/sim/depth_2025_07"


def wrench_planner_2025_07(log_level):
    """zoh_wrench_planner.launch.py with the 2025-07 gain file (shipped in sim_driver/config)."""
    config = PathJoinSubstitution([FindPackageShare("wrench_planner"), "config", "wrench_planner.param.yaml"])
    gains = {"p_pid_controller_path": FindPackageShare("sim_driver"),
             "pid_gain_yaml": "config/p_pid_controller_gain_2025_07.yaml"}
    return ComposableNodeContainer(
        name="wrench_planner_container",
        namespace="wrench_planner",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[
            ComposableNode(
                package="wrench_planner",
                plugin="planner::wrench_planner::ZeroOrderHold",
                namespace="planner/wrench_planner",
                name="zoh_wrench_planner_component",
                remappings=[("odom", "/localization/odom")],
                parameters=[config],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
            ComposableNode(
                package="wrench_planner",
                plugin="planner::wrench_planner::WrenchPlanner",
                namespace="planner/wrench_planner",
                name="wrench_planner_component",
                remappings=[
                    ("odom", "/localization/odom"),
                    ("robot_force", "/driver/actuator_rp2040_driver/robot_force"),
                    ("targets", "/rt_pose_plotter/targets"),
                ],
                parameters=[config, gains],  # later entries win
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
        ],
        arguments=["--ros-args", "--log-level", log_level],
        output="screen",
    )


def stack(context):
    log_level = LaunchConfiguration("log_level")
    controller = LaunchConfiguration("controller").perform(context)
    if controller not in ("current", "2025_07"):
        raise RuntimeError(f"controller must be 'current' or '2025_07', got {controller!r}")
    july = controller == "2025_07"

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

    actions = [
        Node(package="sim_driver", executable="sim_driver", name="sim_driver", output="screen",
             parameters=[{"depth_topic": JULY_DEPTH_TOPIC}] if july else []),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("localization"), "launch", "localization_components.launch.py"]),
            launch_arguments={"log_level": log_level}.items(),
        ),
        actuator,
    ]
    if july:
        actions += [
            Node(package="sim_driver", executable="depth_odometry_2025_07", name="depth_odometry_2025_07",
                 output="screen", parameters=[{"depth_topic": JULY_DEPTH_TOPIC}]),
            wrench_planner_2025_07(log_level),
        ]
    else:
        actions.append(IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("wrench_planner"), "launch", "zoh_wrench_planner.launch.py"]),
            launch_arguments={"log_level": log_level}.items(),
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("log_level", default_value="warn"),
        DeclareLaunchArgument("controller", default_value="current", description="current | 2025_07"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="follow /clock"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        OpaqueFunction(function=stack),
    ])
