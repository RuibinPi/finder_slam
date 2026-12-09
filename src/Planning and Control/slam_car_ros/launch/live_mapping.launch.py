from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration("world_frame")
    clock = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    input_params = {
        "pose_topic": ParameterValue(LaunchConfiguration("pose_topic"), value_type=str),
        "cloud_topic": ParameterValue(LaunchConfiguration("cloud_topic"), value_type=str),
        "world_frame": ParameterValue(world, value_type=str),
        "max_range": ParameterValue(LaunchConfiguration("max_range"), value_type=float),
        "use_sim_time": clock,
    }
    rviz_config = PathJoinSubstitution([
        FindPackageShare("slam_car_ros"), "config", "search_live.rviz",
    ])
    # 默认接队友的 DM-VIO 话题，也可以用启动参数换成其他话题。
    return LaunchDescription([
        DeclareLaunchArgument("pose_topic", default_value="/metric_pose"),
        DeclareLaunchArgument("cloud_topic", default_value="/dmvio/map_points"),
        DeclareLaunchArgument("world_frame", default_value="dmvio_world"),
        DeclareLaunchArgument("sensor_frame", default_value=""),
        DeclareLaunchArgument("max_range", default_value="4.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("mock_inputs", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(
            package="slam_car_ros",
            executable="search_live",
            output="screen",
            parameters=[{
                **input_params,
                "sensor_frame": ParameterValue(LaunchConfiguration("sensor_frame"), value_type=str),
            }],
        ),
        Node(
            package="slam_car_ros",
            executable="mock_dmvio",
            output="screen",
            parameters=[input_params],
            condition=IfCondition(LaunchConfiguration("mock_inputs")),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config, "-f", world],
            parameters=[{"use_sim_time": clock}],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
