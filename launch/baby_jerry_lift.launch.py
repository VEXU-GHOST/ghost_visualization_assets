"""Drive a rough rectangular lift from live or replayed GHOST motor feedback."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    assets = Path(get_package_share_directory("ghost_visualization_assets"))
    description = (assets / "baby_jerry/urdf/baby_jerry.urdf").read_text(encoding="utf-8")
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="Set true for ros2 bag play --clock."),
        DeclareLaunchArgument("motor_zero_deg", default_value="132.0",
                              description="Estimated base encoder reading for the inspected Clyde bag."),
        DeclareLaunchArgument("meters_per_degree", default_value="0.0003",
                              description="Provisional visual scale, not calibrated physical travel."),
        DeclareLaunchArgument("zero_on_first_message", default_value="false",
                              description="Use only when the first feedback arrives with the lift lowered."),
        DeclareLaunchArgument("sensor_topic", default_value="/v5/sensor_update"),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            name="baby_jerry_lift_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": use_sim_time}],
            remappings=[("joint_states", "/visualization/joint_states"),
                        ("robot_description", "/visualization/robot_description")],
            output="screen",
        ),
        Node(
            package="ghost_visualization_assets", executable="lift_joint_state_publisher.py",
            name="lift_joint_state_publisher",
            parameters=[{
                "use_sim_time": use_sim_time,
                "sensor_topic": LaunchConfiguration("sensor_topic"),
                "motor_zero_deg": ParameterValue(LaunchConfiguration("motor_zero_deg"), value_type=float),
                "meters_per_degree": ParameterValue(LaunchConfiguration("meters_per_degree"), value_type=float),
                "zero_on_first_message": ParameterValue(
                    LaunchConfiguration("zero_on_first_message"), value_type=bool),
            }],
            output="screen",
        ),
    ])
