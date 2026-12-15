# Copyright 2026 mas2027
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Standalone map_server + MINCO + MPC navigation bringup."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    FrontendLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from mas2027_nav_bringup.configuration import (
    parameter_files,
    read_manifest,
    resolve_map_files,
    resolve_navigation_map,
    split_navigation_parameters,
)


def _launch_setup(context):
    bringup_dir = get_package_share_directory("mas2027_nav_bringup")
    manifest = read_manifest(
        LaunchConfiguration("navigation_config").perform(context),
        LaunchConfiguration("map_source").perform(context).strip(),
    )
    map_source = manifest["map_source"]
    launch_dir = os.path.join(bringup_dir, "launch")
    system_first_library_path = os.pathsep.join(
        ["/lib/x86_64-linux-gnu", os.environ.get("LD_LIBRARY_PATH", "")]
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    use_nav_serial = LaunchConfiguration("use_nav_serial")
    nav_serial_device = LaunchConfiguration("nav_serial_device")
    use_odom_localizer = LaunchConfiguration("use_odom_localizer")
    use_foxglove = LaunchConfiguration("use_foxglove")
    foxglove_address = LaunchConfiguration("foxglove_address")
    foxglove_port = LaunchConfiguration("foxglove_port")
    control_overrides = {}
    output_topic = LaunchConfiguration("output_topic").perform(context).strip()
    if output_topic:
        control_overrides["node.topics.cmd_vel_pub"] = output_topic
    normal_mode = LaunchConfiguration("normal_mode").perform(context).strip()
    if normal_mode:
        control_overrides["node.chassis_mode"] = int(normal_mode)

    lio_params = os.path.join(bringup_dir, "config", "small_point_lio_params.yaml")
    map_files = resolve_map_files(manifest)
    config_dir = LaunchConfiguration("config_dir").perform(context)
    map_config_dir = LaunchConfiguration("map_config_dir").perform(context)
    executor_params, map_params = split_navigation_parameters(parameter_files(config_dir, map_config_dir))
    map_files["terrain_msgpack"] = resolve_navigation_map(map_params, get_package_share_directory("map_server"))
    os.makedirs(manifest["log_dir"], exist_ok=True)
    executor_params.setdefault(
        "planner.performance.minco_csv_path",
        os.path.join(manifest["log_dir"], "minco_perf_detailed.csv"),
    )
    startup_params = {
        "use_sim_time": use_sim_time,
        "node.map_source": map_source,
        **control_overrides,
    }
    map_params["use_sim_time"] = use_sim_time
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "robot_state_publisher_launch.py")
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )
    mid360_driver = Node(
        package="mid360_driver",
        executable="mid360_driver_node",
        name="mid360_driver",
        output="screen",
        parameters=[lio_params, {"use_sim_time": use_sim_time}],
    )
    small_point_lio = Node(
        package="small_point_lio",
        executable="small_point_lio_node",
        name="small_point_lio",
        output="screen",
        parameters=[lio_params, {"use_sim_time": use_sim_time, "publish_odom_tf": False}],
    )
    odom_localizer = Node(
        package="odom_localizer",
        executable="odom_localizer_node",
        name="odom_localizer",
        output="screen",
        emulate_tty=True,
        condition=IfCondition(use_odom_localizer),
        additional_env={"LD_LIBRARY_PATH": system_first_library_path},
        parameters=[
            os.path.join(get_package_share_directory("odom_localizer"), "config", "params.yaml"),
            {
                "map.prior_pcd_file": map_files.get("localization_pcd", ""),
                "use_sim_time": use_sim_time,
                "tf.publish_direct": False,
            },
        ],
    )
    tf_maintainer = Node(
        package="tf_maintainer",
        executable="tf_maintainer_node",
        name="tf_maintainer",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "publish_odom_to_base": True,
                "publish_map_to_odom": True,
            }
        ],
    )
    nav_executor = Node(
        package="mas2027_nav_executor",
        executable="mas2027_nav_executor_node",
        output="screen",
        emulate_tty=True,
        additional_env={
            "LD_LIBRARY_PATH": system_first_library_path,
            "OMP_NUM_THREADS": "2",
            "OMP_WAIT_POLICY": "PASSIVE",
        },
        parameters=[executor_params, startup_params],
    )
    map_server = Node(
        package="map_server", executable="map_server_node", name="map_server",
        output="screen", emulate_tty=True,
        additional_env={"LD_LIBRARY_PATH": system_first_library_path},
        parameters=[map_params],
    )
    nav_serial_bridge = Node(
        package="nav_serial_bridge",
        executable="nav_serial_bridge_node",
        name="nav_serial_bridge",
        output="screen",
        emulate_tty=True,
        condition=IfCondition(use_nav_serial),
        parameters=[{
            "device": nav_serial_device,
        }],
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "rviz_config": os.path.join(bringup_dir, "rviz", "nav_executor_view.rviz"),
            "fixed_frame": executor_params["node.frames.map"],
            "global_input": executor_params["node.topics.global_map_sub"],
            "local_input": executor_params["node.topics.local_map_sub"],
        }.items(),
    )
    # 默认随 nav 栈起 bridge：8766 避开 mapping Web UI 占用的 8765。
    # SSH 隧道场景绑 127.0.0.1；直连改 foxglove_address:=0.0.0.0。
    # 不需要可视化时用 use_foxglove:=False；已有独立 bridge 时也关掉，避免端口冲突。
    foxglove_bridge = None
    if use_foxglove.perform(context).lower() in ("true", "1"):
        foxglove_bridge = IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("foxglove_bridge"),
                    "launch",
                    "foxglove_bridge_launch.xml",
                )
            ),
            condition=IfCondition(use_foxglove),
            launch_arguments={
                "address": foxglove_address,
                "port": foxglove_port,
                "use_sim_time": use_sim_time,
            }.items(),
        )

    actions = [
        LogInfo(msg=(
            f"Navigation mode={map_source}, manifest={manifest['path']}, "
            f"config_dir={os.path.realpath(os.path.expanduser(config_dir))}, "
            f"map_config_dir={os.path.realpath(os.path.expanduser(map_config_dir))}, "
            f"maps={map_files}, logs={manifest['log_dir']}"
        )),
        robot_state_publisher,
        mid360_driver,
        small_point_lio,
        odom_localizer,
        tf_maintainer,
        map_server,
        nav_executor,
        nav_serial_bridge,
        rviz,
    ]
    if foxglove_bridge is not None:
        actions.append(foxglove_bridge)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("navigation_config", default_value=os.path.join(
            get_package_share_directory("mas2027_nav_bringup"), "config", "navigation_map.yaml")),
        DeclareLaunchArgument("config_dir", default_value=os.path.join(
            get_package_share_directory("mas2027_nav_executor"), "config")),
        DeclareLaunchArgument("map_config_dir", default_value=os.path.join(
            get_package_share_directory("map_server"), "config")),
        DeclareLaunchArgument("map_source", default_value="", description="prior; online exploration is currently disabled"),
        DeclareLaunchArgument("use_sim_time", default_value="False"),
        # RViz 默认关闭，需要图形窗口时显式传 use_rviz:=True。
        DeclareLaunchArgument("use_rviz", default_value="false"),
        # CDC1 发送 vx/vy、小 yaw ref 和 follow_gimbal 跟随模式请求；底盘角速度由下位机生成。
        # 只观察导航时用 use_nav_serial:=False 关掉硬件输出。
        DeclareLaunchArgument("use_nav_serial", default_value="True"),
        DeclareLaunchArgument(
            "nav_serial_device",
            default_value="",
        ),
        DeclareLaunchArgument("use_odom_localizer", default_value="True"),
        DeclareLaunchArgument("use_foxglove", default_value="True"),
        DeclareLaunchArgument("foxglove_address", default_value="127.0.0.1"),
        DeclareLaunchArgument("foxglove_port", default_value="8766"),
        DeclareLaunchArgument("output_topic", default_value="", description="Empty uses node_params.yaml"),
        DeclareLaunchArgument("normal_mode", default_value="", description="Empty uses node.chassis_mode from node_params.yaml"),
        OpaqueFunction(function=_launch_setup),
    ])
