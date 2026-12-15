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

"""Navigation configuration and map paths, shared by launch and packaging."""

import argparse
from pathlib import Path

import yaml


PARAMETER_FILES = (
    "node_params.yaml",
    "planner_params.yaml",
    "mpc_params.yaml",
)
MAP_PARAMETER_FILES = ("params.yaml",)


def read_manifest(path, map_source=""):
    path = Path(path).expanduser().resolve()
    with path.open(encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict):
        raise ValueError(f"{path}: expected a mapping")
    mode = map_source or document.get("map_source")
    if mode != "prior":
        raise ValueError(f"{path}: only prior navigation is enabled")
    root = document.get("map_root", "..")
    log_dir = document.get("log_dir", "~/.local/state/mas_nav")
    if not isinstance(root, str) or not root.strip():
        raise ValueError(f"{path}: map_root must be a non-empty path")
    if not isinstance(log_dir, str) or not log_dir.strip():
        raise ValueError(f"{path}: log_dir must be a non-empty path")

    def resolve(value):
        expanded = Path(value).expanduser()
        return (path.parent / expanded).resolve()

    return {
        "path": str(path),
        "map_source": mode,
        "map_root": str(resolve(root)),
        "log_dir": str(resolve(log_dir)),
        "map_files": document.get("map_files", {}),
    }


def resolve_map_files(manifest):
    """Resolve only localization PCD from the bringup manifest."""
    files = manifest["map_files"]
    if not isinstance(files, dict):
        raise ValueError(f"{manifest['path']}: map_files must be a mapping")
    resolved = {}
    if set(files) - {"localization_pcd"}:
        raise ValueError("map_files accepts only localization_pcd. Please configure global_map.nav_map_path in map_server params.yaml")
    for key in ("localization_pcd",):
        value = files.get(key)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{manifest['path']}: map_files.{key} must name a file")
        path = (Path(manifest["map_root"]) / Path(value).expanduser()).resolve()
        if not path.is_file():
            raise ValueError(f"{manifest['path']}: map_files.{key} does not exist: {path}")
        resolved[key] = str(path)
    return resolved


def resolve_navigation_map(map_parameters, package_share):
    """Validate the configured msgpack without replacing the node parameter."""
    value = map_parameters.get("global_map.nav_map_path")
    if not isinstance(value, str) or not value.strip():
        raise ValueError("global_map.nav_map_path must name a msgpack file in map_server params.yaml")
    path = (Path(package_share) / value).resolve()
    if not path.is_file():
        raise ValueError(f"global_map.nav_map_path does not exist: {path}")
    return str(path)


def _leaves(document, prefix=""):
    for key, value in document.items():
        name = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            yield from _leaves(value, name)
        else:
            yield name, value


def _parameters(paths):
    owners = {}
    for path in map(Path, paths):
        if not path.is_file():
            raise ValueError(f"Missing navigation parameter file: {path}")
        with path.open(encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        try:
            parameters = document["/**"]["ros__parameters"]
        except (KeyError, TypeError) as error:
            raise ValueError(f"{path}: missing /**.ros__parameters mapping") from error
        if not isinstance(parameters, dict):
            raise ValueError(f"{path}: ros__parameters must be a mapping")
        for key, value in _leaves(parameters):
            if key in owners:
                raise ValueError(f"{path}: duplicate parameter {key}, also in {owners[key]}")
            owners[key] = path
            if key.startswith(("planner.rog_map.", "planner.online_global_map.", "maps.")):
                raise ValueError(f"{path}: deprecated map parameter {key}")
            yield key, value


def parameter_files(config_dir, map_config_dir):
    """Only the selected executor and map_server files contribute parameters."""
    paths = [Path(config_dir).expanduser().resolve() / name for name in PARAMETER_FILES]
    paths.extend(Path(map_config_dir).expanduser().resolve() / name for name in MAP_PARAMETER_FILES)
    # Validate here as callers can also pass these paths directly to launch_ros.
    dict(_parameters(paths))
    return [str(path) for path in paths]


def split_navigation_parameters(paths):
    """Wire both GridMap subscribers to the selected map_server configuration."""
    navigation, maps = {}, {}
    for key, value in _parameters(paths):
        if key.startswith(("global_map.", "local_map.")) or key == "visualise_enable":
            maps[key] = value
        else:
            navigation[key] = value

    # Standalone executor YAML provides defaults. The combined launch has one source
    # for each map endpoint, including non-default topics and coordinate frames.
    for publisher, subscriber, fallback in (
        ("global_map.map_pub_topic", "node.topics.global_map_sub", "/global_map"),
        ("local_map.map_pub_topic", "node.topics.local_map_sub", "/local_map"),
        ("global_map.frame_id", "node.frames.map", "map"),
        ("local_map.frame_id", "node.frames.odom", "odom"),
    ):
        value = maps.get(publisher, fallback)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{publisher} must be nonempty")
        navigation[subscriber] = value
    return navigation, maps


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest")
    for filename in resolve_map_files(read_manifest(parser.parse_args().manifest)).values():
        print(filename)
