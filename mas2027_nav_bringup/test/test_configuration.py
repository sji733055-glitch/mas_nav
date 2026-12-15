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

import importlib.util
from pathlib import Path
import tempfile
import shutil
import subprocess
import sys
import unittest

import yaml

SOURCE = Path(__file__).resolve().parents[1]
MAP_CONFIG = SOURCE.parent / 'mas2027_perception/map_server/config'
spec = importlib.util.spec_from_file_location('navigation_configuration', SOURCE / 'mas2027_nav_bringup/configuration.py')
configuration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(configuration)


class ConfigurationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def manifest(self, **values):
        path = self.root / 'profile.yaml'
        path.write_text(yaml.safe_dump({'map_source': 'prior', **values}))
        return path

    def bundle(self):
        maps = self.root / 'maps with spaces'
        maps.mkdir()
        for name in ['cloud.pcd', 'terrain.msgpack']:
            (maps / name).write_bytes(b'test')
        files = dict(localization_pcd='cloud.pcd')
        return maps, files

    def test_online_is_preserved_but_not_enabled(self):
        with self.assertRaisesRegex(ValueError, 'only prior navigation is enabled'):
            configuration.read_manifest(self.manifest(map_source='online'))

    def test_manifest_resolves_only_localization_pcd(self):
        maps, files = self.bundle()
        manifest = configuration.read_manifest(self.manifest(map_source='prior', map_root=maps.name, map_files=files))
        resolved = configuration.resolve_map_files(manifest)
        self.assertEqual(set(resolved), {'localization_pcd'})
        self.assertEqual(resolved['localization_pcd'], str(maps / 'cloud.pcd'))

    def test_absolute_map_root_and_mode_override(self):
        maps, files = self.bundle()
        manifest = configuration.read_manifest(self.manifest(map_root=str(maps), map_files=files), 'prior')
        self.assertEqual(manifest['map_source'], 'prior')
        self.assertEqual(configuration.resolve_map_files(manifest)['localization_pcd'], str(maps / 'cloud.pcd'))

    def test_missing_localization_pcd_is_rejected(self):
        maps, files = self.bundle()
        (maps / 'cloud.pcd').unlink()
        manifest = configuration.read_manifest(self.manifest(map_source='prior', map_root=str(maps), map_files=files))
        with self.assertRaisesRegex(ValueError, 'localization_pcd does not exist'):
            configuration.resolve_map_files(manifest)

    def test_manifest_cannot_override_navigation_map(self):
        maps, files = self.bundle()
        files['terrain_msgpack'] = 'terrain.msgpack'
        manifest = configuration.read_manifest(self.manifest(map_root=str(maps), map_files=files))
        with self.assertRaisesRegex(ValueError, 'configure global_map.nav_map_path'):
            configuration.resolve_map_files(manifest)

    def test_navigation_map_path_is_relative_to_package_share(self):
        maps, _ = self.bundle()
        parameters = {'global_map.nav_map_path': f'{maps.name}/terrain.msgpack'}
        self.assertEqual(configuration.resolve_navigation_map(parameters, self.root), str(maps / 'terrain.msgpack'))

    def test_navigation_map_accepts_external_absolute_path(self):
        maps, _ = self.bundle()
        parameters = {'global_map.nav_map_path': str(maps / 'terrain.msgpack')}
        self.assertEqual(configuration.resolve_navigation_map(parameters, '/unused/package'), str(maps / 'terrain.msgpack'))

    def test_empty_or_missing_navigation_map_is_rejected(self):
        for value in ['', 'missing.msgpack', None]:
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'global_map.nav_map_path'):
                configuration.resolve_navigation_map({'global_map.nav_map_path': value}, self.root)

    def test_unknown_mode_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'only prior navigation is enabled'):
            configuration.read_manifest(self.manifest(map_source='wrong'))

    def test_parameter_files_have_no_duplicate_keys(self):
        paths = configuration.parameter_files(SOURCE.parent / 'mas2027_nav_executor/config', MAP_CONFIG)
        seen = set()
        def flatten(value, prefix=''):
            for key, child in value.items():
                name = f'{prefix}.{key}' if prefix else key
                if isinstance(child, dict):
                    yield from flatten(child, name)
                else:
                    yield name
        for path in paths:
            document = yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
            for key in flatten(document):
                self.assertNotIn(key, seen, f'{path}: duplicate {key}')
                seen.add(key)
        self.assertNotIn('node.map_source', seen)
        self.assertIn('local_map.sensor_offset', seen)

    def test_map_files_are_owned_by_map_server(self):
        paths = configuration.parameter_files(SOURCE.parent / 'mas2027_nav_executor/config', MAP_CONFIG)
        map_paths = [Path(path) for path in paths if Path(path).name in configuration.MAP_PARAMETER_FILES]
        self.assertEqual(len(map_paths), 1)
        self.assertTrue(all(path.parent == MAP_CONFIG for path in map_paths))
        navigation, maps = configuration.split_navigation_parameters(paths)
        self.assertIn('global_map.nav_map_path', maps)
        self.assertEqual(maps['local_map.cloud_topic'], '/cloud_registered_full')
        self.assertEqual(maps['local_map.frame_id'], 'odom')
        self.assertEqual(maps['local_map.sensor_offset'], [0.0156, -0.1978, 0.1100])
        self.assertTrue(all(key == 'visualise_enable' or key.startswith(('global_map.', 'local_map.')) for key in maps))
        self.assertFalse(any(key.startswith(('global_map.', 'local_map.')) for key in navigation))
        self.assertIn('node.frames.odom', navigation)
        self.assertNotIn('node.frames.odom', maps)

    def test_missing_map_config_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Missing navigation parameter file'):
            configuration.parameter_files(SOURCE.parent / 'mas2027_nav_executor/config', self.root)

    def test_missing_parameter_file_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Missing navigation parameter file'):
            configuration.parameter_files(self.root, MAP_CONFIG)

    def test_duplicate_parameter_is_rejected_at_startup(self):
        original = SOURCE.parent / 'mas2027_nav_executor/config'
        for name in configuration.PARAMETER_FILES:
            shutil.copy(original / name, self.root / name)
        path = self.root / 'mpc_params.yaml'
        document = yaml.safe_load(path.read_text())
        document['/**']['ros__parameters']['node'] = {'control_rate_hz': 10.0}
        path.write_text(yaml.safe_dump(document))
        with self.assertRaisesRegex(ValueError, 'duplicate parameter node.control_rate_hz'):
            configuration.parameter_files(self.root, MAP_CONFIG)

    def test_duplicate_across_executor_and_map_configs_is_rejected(self):
        map_copy = self.root / 'map'
        map_copy.mkdir()
        for name in configuration.MAP_PARAMETER_FILES:
            shutil.copy(MAP_CONFIG / name, map_copy / name)
        path = map_copy / 'params.yaml'
        document = yaml.safe_load(path.read_text())
        document['/**']['ros__parameters']['node'] = {'control_rate_hz': 10.0}
        path.write_text(yaml.safe_dump(document))
        with self.assertRaisesRegex(ValueError, 'duplicate parameter node.control_rate_hz'):
            configuration.parameter_files(SOURCE.parent / 'mas2027_nav_executor/config', map_copy)

    def test_packaging_requires_complete_prior_maps(self):
        script = SOURCE / 'mas2027_nav_bringup/configuration.py'
        result = subprocess.run([sys.executable, str(script), str(self.manifest())], capture_output=True)
        self.assertNotEqual(result.returncode, 0)

    def test_default_prior_bundle_is_complete(self):
        manifest = configuration.read_manifest(SOURCE / 'config/navigation_map.yaml', 'prior')
        self.assertEqual(len(configuration.resolve_map_files(manifest)), 1)
        paths = configuration.parameter_files(SOURCE.parent / 'mas2027_nav_executor/config', MAP_CONFIG)
        _, maps = configuration.split_navigation_parameters(paths)
        self.assertTrue(Path(configuration.resolve_navigation_map(maps, MAP_CONFIG.parent)).is_file())


if __name__ == '__main__':
    unittest.main()
