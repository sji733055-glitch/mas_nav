#include "map_data/global_map.hpp"
#include "map_data/type_utils.hpp"
#include <cmath>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <vector>

#include <msgpack.hpp>

namespace map_data {

GlobalMap::GlobalMap(const std::string& path) {
    loadFromFile(path);
    buildOccupancyGrid();
    buildEsdf();
}

void GlobalMap::loadFromFile(const std::string& path) {
    //从path加载文件
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        throw std::runtime_error("Failed to open " + path);
    }
    std::vector<char> buffer(
        (std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    if (buffer.empty()) {
        throw std::runtime_error("Empty msgpack file: " + path);
    }
    auto handle = msgpack::unpack(buffer.data(), buffer.size());
    auto obj = handle.get();
    if (obj.type != msgpack::type::MAP) {
        throw std::runtime_error("Msgpack root must be a MAP");
    }
    const auto fields = obj.as<std::map<std::string, msgpack::object>>();
    //定义lambda函数用来获取必需的字段，如果缺少字段则抛出异常
    const auto required = [&](const char* name) -> const msgpack::object& {
        const auto it = fields.find(name);
        if (it == fields.end()) {
            throw std::runtime_error("Missing required field: " + std::string(name));
        }
        return it->second;
    };

    const int width = required("width").as<int>();
    const int height = required("height").as<int>();
    const double resolution = required("resolution").as<double>();

    const double origin_x = required("origin_x").as<double>();
    const double origin_y = required("origin_y").as<double>();
    const double origin_theta = required("origin_theta").as<double>();
    if (!std::isfinite(origin_theta) || std::abs(origin_theta) > 1e-9) {
        throw std::runtime_error(
            "origin_theta must be finite and zero for an axis-aligned map");
    }
    //构造几何基类
    grid_ = GridGeometry2D(width, height, resolution, origin_x, origin_y);

    //读取地形标签
    const auto& terrain = required("terrain");

    if (terrain.type != msgpack::type::ARRAY || terrain.via.array.size != grid_.cellCount()) {
        throw std::runtime_error("Invalid terrain array size or type");
    }

    terrain_labels_.resize(grid_.cellCount());

    for (std::size_t i = 0; i < terrain_labels_.size(); ++i) {
        terrain_labels_[i] = terrain.via.array.ptr[i].as<uint8_t>();
    }
}
void GlobalMap::buildOccupancyGrid() {
    if (!grid_.isValid()) {
        throw std::logic_error("Map geometry has not been initialized");
    }

    const auto count = grid_.cellCount();

    if (terrain_labels_.size() != count) {
        throw std::runtime_error("Terrain size does not match map geometry");
    }

    occupancy_.resize(count);

    for (std::size_t i = 0; i < count; ++i) {
        const uint8_t label = terrain_labels_[i];

        if (label > static_cast<uint8_t>(TerrainType::TUNNEL)) {
            throw std::runtime_error("Invalid terrain label: " + std::to_string(label));
        }

        const bool occupied = label == static_cast<uint8_t>(TerrainType::OBSTACLE);

        occupancy_[i] = static_cast<int8_t>(occupied ? Occupancy2D::OCCUPIED : Occupancy2D::FREE);
    }
}

void GlobalMap::buildEsdf() {
    if (occupancy_.size() != grid_.cellCount()) {
        throw std::logic_error("Occupancy grid has not been built");
    }

    esdf_.build_esdf(grid_, makeEsdfMask(occupancy_, false));
}
}
