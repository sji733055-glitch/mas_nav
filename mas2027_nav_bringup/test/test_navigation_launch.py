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

"""Check launch profiles without starting ROS processes or hardware."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import yaml

from launch import LaunchContext

SOURCE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SOURCE))
spec = importlib.util.spec_from_file_location('navigation_launch', SOURCE / 'launch/nav_executor_launch.py')
launch_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch_module)


class CaptureNode:
    def __init__(self, **kwargs):
        self.values = kwargs


class NavigationLaunchTest(unittest.TestCase):
    def launch(self, mode, map_config_dir=None):
        context = LaunchContext()
        context.launch_configurations.update({
            'navigation_config': str(SOURCE / 'config/navigation_map.yaml'),
            'config_dir': str(SOURCE.parent / 'mas2027_nav_executor/config'),
            'map_config_dir': str(map_config_dir or SOURCE.parent / 'mas2027_perception/map_server/config'),
            'map_source': mode, 'output_topic': '', 'normal_mode': '',
            'use_foxglove': 'false',
        })
        original = launch_module.get_package_share_directory
        def package(name):
            if name == 'mas2027_nav_bringup':
                return str(SOURCE)
            if name == 'odom_localizer':
                return str(SOURCE.parent / 'mas2027_perception/Localization/odom_localizer')
            if name == 'map_server':
                return str(SOURCE.parent / 'mas2027_perception/map_server')
            return original(name)
        with tempfile.TemporaryDirectory() as temporary:
            read = launch_module.read_manifest
            def manifest(*args):
                result = read(*args)
                result['log_dir'] = temporary
                return result
            with patch.object(launch_module, 'Node', CaptureNode), patch.object(launch_module, 'read_manifest', manifest), patch.object(launch_module, 'get_package_share_directory', package):
                actions = launch_module._launch_setup(context)
        return [action.values for action in actions if isinstance(action, CaptureNode)]

    def test_online_launch_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'only prior navigation is enabled'):
            self.launch('online')

    def test_prior_has_matching_map_bundle(self):
        nodes = self.launch('prior')
        packages = {node['package'] for node in nodes}
        self.assertIn('map_server', packages)
        self.assertIn('odom_localizer', packages)
        server = next(node for node in nodes if node['package'] == 'map_server' and node['executable'] == 'map_server_node')['parameters'][0]
        executor = next(node for node in nodes if node['package'] == 'mas2027_nav_executor')
        overrides = {key: value for item in executor['parameters'] if isinstance(item, dict) for key, value in item.items()}
        self.assertEqual(overrides['node.map_source'], 'prior')
        self.assertNotIn('map_yaml_path', server)
        map_package = SOURCE.parent / 'mas2027_perception/map_server'
        self.assertTrue((map_package / server['global_map.nav_map_path']).is_file())
        self.assertEqual(server['global_map.map_pub_topic'], '/global_map')
        self.assertNotIn('global_map.pub_freq', server)
        self.assertEqual(server['local_map.cloud_topic'], '/cloud_registered_full')
        self.assertEqual(server['local_map.odom_topic'], '/Odometry')
        self.assertEqual(server['local_map.sensor_offset'], [0.0156, -0.1978, 0.1100])
        self.assertNotIn('global_map.direction_map_pub_topic', server)
        self.assertEqual(overrides['node.topics.local_map_sub'], '/local_map')
        self.assertEqual(overrides['node.topics.global_map_sub'], '/global_map')
        self.assertNotIn('node.topics.global_direction_map_sub', overrides)
        servers = [node for node in nodes if node['package'] == 'map_server']
        self.assertEqual(len(servers), 1)
        self.assertEqual(servers[0]['name'], 'map_server')
        self.assertTrue(all(key in ('visualise_enable', 'use_sim_time') or key.startswith(('global_map.', 'local_map.')) for key in server))
        self.assertFalse(any('snapshot' in key or 'online_global_map' in key for key in server))
        self.assertFalse(any(key.startswith(('global_map.', 'local_map.', 'maps.')) for key in overrides))

    def test_custom_grid_endpoints_follow_map_server(self):
        original = SOURCE.parent / 'mas2027_perception/map_server/config/params.yaml'
        document = yaml.safe_load(original.read_text())
        params = document['/**']['ros__parameters']
        params['global_map'].update(map_pub_topic='/arena/grid', frame_id='arena')
        params['local_map'].update(map_pub_topic='/near/grid', frame_id='odometry')
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'params.yaml').write_text(yaml.safe_dump(document))
            nodes = self.launch('prior', root)
        executor = next(node for node in nodes if node['package'] == 'mas2027_nav_executor')
        settings = executor['parameters'][0]
        self.assertEqual(settings['node.topics.global_map_sub'], '/arena/grid')
        self.assertEqual(settings['node.topics.local_map_sub'], '/near/grid')
        self.assertEqual(settings['node.frames.map'], 'arena')
        self.assertEqual(settings['node.frames.odom'], 'odometry')
        self.assertNotIn('visualise_enable', settings)

    def test_map_config_selects_navigation_map_without_manifest_override(self):
        original = SOURCE.parent / 'mas2027_perception/map_server/config/params.yaml'
        document = yaml.safe_load(original.read_text())
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            selected = root / 'custom terrain.msgpack'
            selected.write_bytes(b'test')
            document['/**']['ros__parameters']['global_map']['nav_map_path'] = str(selected)
            (root / 'params.yaml').write_text(yaml.safe_dump(document))
            nodes = self.launch('prior', root)
        server = next(node for node in nodes if node['package'] == 'map_server')
        self.assertEqual(server['parameters'][0]['global_map.nav_map_path'], str(selected))




if __name__ == '__main__':
    unittest.main()
