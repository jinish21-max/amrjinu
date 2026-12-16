import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("three_wheel_robot")
    desc = xacro.process_file(os.path.join(pkg, "urdf", "robot.urdf.xacro")).toxml()
    world = os.path.join(pkg, "worlds", "closed_arena.world")
    ekf_config = os.path.join(pkg, "config", "ekf.yaml")

    args = [
        DeclareLaunchArgument(k, default_value=v)
        for k, v in [("x", "0.0"), ("y", "0.0"), ("z", "0.1"), ("yaw", "0.0")]
    ]

    return LaunchDescription(args + [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": desc, "use_sim_time": True}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("gazebo_ros"),
                    "launch",
                    "gazebo.launch.py",
                )
            ),
            launch_arguments={"world": world}.items(),
        ),
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            output="screen",
            arguments=[
                "-topic", "robot_description",
                "-entity", "three_wheel_robot",
                "-x", LaunchConfiguration("x"),
                "-y", LaunchConfiguration("y"),
                "-z", LaunchConfiguration("z"),
                "-Y", LaunchConfiguration("yaw"),
            ],
        ),
        Node(
            package="three_wheel_robot",
            executable="odom_node",
            name="odom_node",
            output="screen",
            parameters=[{"use_sim_time": True, "publish_tf": False}],
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[ekf_config, {"use_sim_time": True}],
            remappings=[("odometry/filtered", "/odom")],
        ),
    ])
