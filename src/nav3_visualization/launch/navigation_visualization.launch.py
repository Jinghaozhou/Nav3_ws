"""Show the map, planned paths and the robot's measured localization trail."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    workspace = Path(get_package_prefix("nav3_visualization")).parent
    rviz_file = Path(get_package_share_directory("nav3_visualization")) / "rviz/nav3_navigation.rviz"
    default_map = workspace / "data/maps/building_split_space_viz_space10_open.pcd"
    return LaunchDescription([
        DeclareLaunchArgument("map_pcd", default_value=str(default_map)),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        Node(package="nav3_visualization", executable="map_publisher.py",
             name="nav3_visual_map_publisher", output="screen",
             parameters=[{"map_pcd": LaunchConfiguration("map_pcd")}]),
        Node(package="nav3_visualization", executable="route_markers.py", output="screen"),
        Node(package="localization_path_recorder", executable="localization_path_recorder_node",
             namespace="localization", name="path_recorder", output="screen",
             parameters=[{"map_frame": "map", "tracked_frame": "base_link",
                          "sample_hz": 5.0, "min_distance_m": 0.05,
                          "max_tf_age_sec": 0.5, "max_poses": 10000}]),
        Node(package="nav3_visualization", executable="endpoint_markers.py",
             name="nav3_endpoint_markers", output="screen"),
        Node(package="rviz2", executable="rviz2", name="nav3_navigation_rviz",
             arguments=["-d", str(rviz_file)], output="screen",
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
