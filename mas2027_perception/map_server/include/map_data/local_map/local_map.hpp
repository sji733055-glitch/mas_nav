#pragma once

#include "map_data/local_map/probmap.hpp"
#include "map_data/grid_geometry_2d.hpp"
#include "map_data/esdf.hpp"

#include <limits>

namespace map_data {

class LocalMap : public ProbMap {
public:
    struct ColumnStats {
        // 有效观测体素数
        int observed_count{0};
        // 占据体素数
        int occupied_count{0};
        //最低与最高占据体素索引
        int occupied_z_min{std::numeric_limits<int>::max()};
        int occupied_z_max{std::numeric_limits<int>::lowest()};
        //占据高度差
        double height_delta{0.0};
        //垂直占据比例
        double vertical_occupancy_ratio{0.0};
    };

    void initLocalMap(const LocalMapConfig::Config& config);
    // 维护二维投影，返回本帧是否有有效观测，供发布端判断。
    bool updateLocalMap(
        const PointCloud& cloud, const Vec3f& sensor_pos, const Vec3f& map_center_pos);

    const GridGeometry2D& grid() const noexcept {
        return grid_;
    }

    // 行优先：index = y * width + x。
    // -1 未知，0 自由，100 障碍。
    const std::vector<int8_t>& occupancy() const noexcept {
        return occupancy_2d_;
    }

    const ESDF& esdf() const noexcept {
        return esdf_;
    }

    // 与 occupancy() 使用相同的行优先索引。
    const std::vector<ColumnStats>& columnStats() const noexcept {
        return column_stats_;
    }

private:
    GridGeometry2D grid_;
    ESDF esdf_;
    std::vector<int8_t> occupancy_2d_;
    std::vector<ColumnStats> column_stats_;

    int projection_z_min_i_{0};
    int projection_z_max_i_{0};
    int ground_z_max_i_{0};
    int clearance_z_max_i_{0};

    void updateProjection();
    ColumnStats scanColumn(int column_id) const;
    Occupancy2D classifyColumn(const ColumnStats& stats) const;
};
}
