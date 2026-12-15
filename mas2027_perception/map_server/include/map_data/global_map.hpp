#pragma once

#include <map_data/grid_geometry_2d.hpp>
#include "map_data/esdf.hpp"
#include <string>
#include <cstdint>
#include <vector>
namespace map_data {

class GlobalMap {
public:
    explicit GlobalMap(const std::string& path);
    const GridGeometry2D& grid() const {
        return grid_;
    }
    const ESDF& esdf() const {
        return esdf_;
    }
    const std::vector<int8_t>& occupancy() const noexcept {
        return occupancy_;
    }
    const std::vector<uint8_t>& terrainLabels() const noexcept {
        return terrain_labels_;
    }

private:
    void loadFromFile(const std::string& path);
    void buildEsdf();
    void buildOccupancyGrid();

    GridGeometry2D grid_;
    ESDF esdf_;
    // 文件中的地形标签。
    std::vector<uint8_t> terrain_labels_;

    // 全局占据状态：0 = 自由，100 = 障碍。
    std::vector<int8_t> occupancy_;
};

}
