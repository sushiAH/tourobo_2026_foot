"""
基本となるnodeを立ち上げるlaunch
  subscribe_twist_node
  publish_odometry_node
  joy2twist_node
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node, PushRosNamespace
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    robot_package_name = "tourobo_2026_foot"
    ld = LaunchDescription()

    # ---- Params ----
    pkg_dir = get_package_share_directory(robot_package_name)

    # ノード定義
    sub_twist_node = Node(
        package=robot_package_name,
        executable="subscribe_twist_node",
    )

    pub_odometry_node = Node(
        package=robot_package_name,
        executable="publish_odometry_node",
    )

    joy2twist_node = Node(
        package=robot_package_name,
        executable="joy2twist_node",
    )

    ld.add_action(sub_twist_node)
    ld.add_action(pub_odometry_node)
    ld.add_action(joy2twist_node)

    return ld
