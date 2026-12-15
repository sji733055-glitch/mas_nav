from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory("map_server"))
    map_server = Node(
        package="map_server",
        executable="map_server_node",
        name="map_server",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="global_map_view",
        output="screen",
        arguments=[
            "-d", LaunchConfiguration("rviz_config"),
            "-f", LaunchConfiguration("fixed_frame"),
        ],
    )
    # A viewer-only child frame lets RViz recognize the fixed frame without localization.
    reference_frame = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="global_map_view_reference",
        output="screen",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", LaunchConfiguration("fixed_frame"),
            "--child-frame-id", "map_server_view_reference",
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=str(package_share / "config" / "params.yaml"),
            description="Map server parameter file.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=str(package_share / "rviz" / "global_map.rviz"),
            description="RViz display configuration.",
        ),
        DeclareLaunchArgument("fixed_frame", default_value="map"),
        RegisterEventHandler(OnProcessExit(
            target_action=map_server,
            on_exit=[EmitEvent(event=Shutdown(reason="Map server exited"))],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=rviz,
            on_exit=[EmitEvent(event=Shutdown(reason="Map viewer closed"))],
        )),
        reference_frame,
        Node(package="map_server", executable="grid_map_view",
             parameters=[LaunchConfiguration("params_file")], output="screen"),
        map_server,
        rviz,
    ])
