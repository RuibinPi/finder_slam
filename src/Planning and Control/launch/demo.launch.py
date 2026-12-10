from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    step_scan_launch = PathJoinSubstitution([
        FindPackageShare("slam_car_step_scan"), "launch", "step_scan.launch.py",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="slam_car_step_scan", executable="mock_step_scan", output="screen"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(step_scan_launch),
            launch_arguments={
                "pose_topic": "/slam_car_step_scan/mock/pose",
                "cloud_topic": "/slam_car_step_scan/mock/points",
                "target_topic": "/slam_car_step_scan/mock/target_point",
                "free_map_topic": "/slam_car_step_scan/mock/free_map",
                "command_topic": "/slam_car_step_scan/cmd_vel_preview",
                "world_frame": "dmvio_world",
                "rviz": LaunchConfiguration("rviz"),
                "use_sim_time": "false",
            }.items(),
        ),
    ])
