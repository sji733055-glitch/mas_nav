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

"""Run the maintained RMUC simulator with the workspace GridMap navigation stack."""

import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mas2027_nav_bringup.competition_grid import build_competition_grid
from mas2027_nav_bringup.configuration import parameter_files, split_navigation_parameters


def navigation_parameters(simulator_path, run_dir):
    def share(package):
        return Path(get_package_share_directory(package))

    prior = run_dir / "rmuc_2025.msgpack"
    ground = build_competition_grid(simulator_path, prior)
    executor_params, map_params = split_navigation_parameters(
        parameter_files(share("mas2027_nav_executor") / "config", share("map_server") / "config")
    )
    # In simulation odom is the world frame. Exclude the field floor from the
    # obstacle projection and keep the real raycasting and synchronization limits.
    map_params.update({
        "use_sim_time": True,
        "global_map.nav_map_path": str(prior),
        "local_map.projection.z_min": ground + 0.07,
        "local_map.projection.z_max": ground + 0.48,
    })
    executor_params.update({
        "use_sim_time": True,
        "node.map_source": "prior",
        "planner.performance.minco_csv_path": str(run_dir / "minco.csv"),
    })
    return executor_params, map_params


def _launch_setup(context):
    run_dir = Path(os.environ.get("MAS_NAV_SIM_RUN_DIR") or tempfile.mkdtemp(prefix="mas_nav_sim_"))
    run_dir = run_dir.expanduser().resolve()
    run_dir.mkdir(parents=True, exist_ok=True)
    executor_params, map_params = navigation_parameters(
        LaunchConfiguration("simulator_path").perform(context), run_dir
    )
    actions = [
        Node(
            package="map_server", executable="grid_map_view", output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")), parameters=[map_params],
        )
    ]
    transform = Node(
        package="tf2_ros", executable="static_transform_publisher", output="screen",
        arguments=["--frame-id", executor_params["node.frames.map"],
                   "--child-frame-id", executor_params["node.frames.odom"]],
        parameters=[{"use_sim_time": True}],
    )
    server = Node(
        package="map_server", executable="map_server_node", output="screen",
        parameters=[map_params],
    )
    executor = Node(
        package="mas2027_nav_executor", executable="mas2027_nav_executor_node",
        output="screen", parameters=[executor_params],
        additional_env={"OMP_NUM_THREADS": "2", "OMP_WAIT_POLICY": "PASSIVE"},
    )
    for action, label in ((transform, "Static TF"), (server, "Map server"), (executor, "Executor")):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=action, on_exit=[Shutdown(reason=f"{label} exited")]
        )))
        actions.append(action)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("simulator_path", description="RMUC simulator asset directory"),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=_launch_setup),
    ])
