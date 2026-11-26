from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config_path", default_value=PathJoinSubstitution(
            [FindPackageShare("msfslam"), "config", "localization.yaml"])),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("status_period_s", default_value="5.0"),
        DeclareLaunchArgument("shutdown_timeout_s", default_value="120.0"),
        Node(package="msfslam", executable="msf_node", name="msfslam", output="screen",
             sigterm_timeout=LaunchConfiguration("shutdown_timeout_s"),
             parameters=[{
                 "config_path": LaunchConfiguration("config_path"),
                 "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                 "status_period_s": ParameterValue(LaunchConfiguration("status_period_s"), value_type=float),
             }]),
    ])
