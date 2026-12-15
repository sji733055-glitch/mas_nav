#pragma once

#include <cstdint>
#include <vector>

namespace map_data {

// 地图文件中的地形标签，数值与现有 msgpack 地图保持一致。
enum class TerrainType : std::uint8_t {
    FREE = 0,
    OBSTACLE = 1,
    SLOPE = 2,
    TUNNEL = 3,
};

// 概率格子的占据状态，与地形标签及消息中的占据数值分别使用。
enum class GridType : std::uint8_t {
    UNKNOW = 0,
    OCCUPIED = 1,
    KNOWFREE = 2,
};

// 全局图、局部图与 GridMap.msg 共用的二维占据值。
enum class Occupancy2D : std::int8_t {
    UNKNOWN = -1,
    FREE = 0,
    OCCUPIED = 100,
};

// ESDF mask 中 0 表示障碍源，1 表示可通行。
inline std::vector<std::uint8_t> makeEsdfMask(
    const std::vector<std::int8_t>& occupancy, bool unknown_as_occupied) {
    std::vector<std::uint8_t> mask;
    mask.reserve(occupancy.size());
    for (const auto value : occupancy) {
        const auto cell = static_cast<Occupancy2D>(value);
        const bool blocked = cell == Occupancy2D::OCCUPIED ||
                             (unknown_as_occupied && cell == Occupancy2D::UNKNOWN);
        mask.push_back(blocked ? 0U : 1U);
    }
    return mask;
}

} // namespace map_data
