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

"""Build a flat-ground navigation prior from the RMUC 2025 simulation mesh."""

from pathlib import Path
import struct
from xml.etree import ElementTree

import numpy as np


def _mesh(model):
    link = ElementTree.parse(model / "model.sdf").find("model/link")
    pose = [float(v) for v in link.findtext("pose").split()]
    mesh = link.find("collision/geometry/mesh")
    scale = [float(v) for v in mesh.findtext("scale", "1 1 1").split()]
    if pose[3:] != [0, 0, 0] or scale != [1, 1, 1]:
        raise ValueError("The competition grid expects an axis-aligned, unscaled RMUC 2025 mesh")
    uri = mesh.findtext("uri")
    if not uri.startswith("model://rmuc_2025/"):
        raise ValueError(f"Unexpected RMUC 2025 collision mesh {uri}")
    stl = model / uri.removeprefix("model://rmuc_2025/")
    with stl.open("rb") as stream:
        stream.seek(80)
        (count,) = struct.unpack("<I", stream.read(4))
        # Binary STL has 12 bytes of normal, 3 vertices and a two-byte attribute.
        faces = np.fromfile(stream, dtype=[("normal", "<f4", 3), ("xyz", "<f4", (3, 3)), ("attr", "<u2")])
    if len(faces) != count or not count or not np.isfinite(faces["xyz"]).all():
        raise ValueError(f"Malformed binary STL at {stl}")
    return faces["xyz"].astype(np.float64) + pose[:3], pose[2]


def _terrain(faces, ground_z):
    # Four samples per 5 cm cell. Only confirmed flat ground is usable in this test.
    resolution = 0.025
    height, width = 640, 1160
    top = np.full((height, width), -np.inf)
    lower = np.floor(faces[:, :, :2].min(axis=1) / resolution).astype(int).clip(min=0)
    upper = np.ceil(faces[:, :, :2].max(axis=1) / resolution).astype(int).clip(max=(width, height))
    for (a, b, c), (x0, y0), (x1, y1) in zip(faces, lower, upper):
        if x1 <= x0 or y1 <= y0:
            continue
        ab, ac = b - a, c - a
        det = ab[0] * ac[1] - ab[1] * ac[0]
        if abs(det) < 1e-12:
            continue
        dx = (np.arange(x0, x1) + 0.5) * resolution - a[0]
        dy = (np.arange(y0, y1)[:, None] + 0.5) * resolution - a[1]
        u = (dx * ac[1] - dy * ac[0]) / det
        v = (ab[0] * dy - ab[1] * dx) / det
        inside = (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
        patch = top[y0:y1, x0:x1]
        np.maximum(patch, a[2] + u * ab[2] + v * ac[2], out=patch, where=inside)
    blocked = (top < ground_z - 0.02) | (top > ground_z + 0.08)
    cells = blocked.reshape(height // 2, 2, width // 2, 2).any(axis=(1, 3))
    cells[[0, -1], :] = True
    cells[:, [0, -1]] = True
    return cells.astype(np.uint8)


def build_competition_grid(simulator_path, output):
    """Write the map_server msgpack and return the world-frame floor height."""
    model = Path(simulator_path) / "rmu_gazebo_simulator/resource/models/rmuc_2025"
    faces, ground_z = _mesh(model)
    terrain = _terrain(faces, ground_z)
    height, width = terrain.shape
    # Fixed msgpack schema. Terrain labels 0 and 1 are one-byte positive fixints.
    def key(name):
        return bytes([0xA0 | len(name)]) + name.encode("ascii")

    with Path(output).open("wb") as stream:
        stream.write(b"\x87")
        for name, value in (("width", width), ("height", height)):
            stream.write(key(name) + struct.pack(">BH", 0xCD, value))
        for name, value in (("resolution", 0.05), ("origin_x", 0), ("origin_y", 0), ("origin_theta", 0)):
            stream.write(key(name) + struct.pack(">Bd", 0xCB, value))
        stream.write(key("terrain") + struct.pack(">BI", 0xDD, terrain.size))
        stream.write(terrain.tobytes())
    return ground_z
