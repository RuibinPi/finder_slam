from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    strings = {
        "pose_topic": "/metric_pose",
        "cloud_topic": "/dmvio/map_points",
        "target_topic": "/target_point",
        "free_map_topic": "/slam_car_step_scan/free_map",
        "world_frame": "dmvio_world",
        "command_topic": "/slam_car_step_scan/cmd_vel_preview",
    }
    world = LaunchConfiguration("world_frame")
    clock = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    config = PathJoinSubstitution([
        FindPackageShare("slam_car_step_scan"), "config", "step_scan.rviz",
    ])
    declarations = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in strings.items()
    ]
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=str)
        for name in strings
    }
    parameters["use_sim_time"] = clock
    # 可选 YAML 用于录入已确认的矩形区域、速度或等待时间。
    settings = LaunchConfiguration("params_file")
    return LaunchDescription(declarations + [
        DeclareLaunchArgument("params_file", default_value=PathJoinSubstitution([
            FindPackageShare("slam_car_step_scan"), "config", "defaults.yaml",
        ])),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(
            package="slam_car_step_scan",
            executable="search_step_scan",
            output="screen",
            parameters=[settings, parameters],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", config, "-f", world],
            parameters=[{"use_sim_time": clock}],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
