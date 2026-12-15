#include "map_data/local_map/local_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace map_data {

void LocalMap::initLocalMap(const LocalMapConfig::Config& config) {
    if (!occupancy_buffer_.empty()) {
        throw std::logic_error("LocalMap is already initialized");
    }

    const auto& projection = config.projection;
    if (!std::isfinite(projection.z_min) || !std::isfinite(projection.z_max) ||
        projection.z_min >= projection.z_max) {
        throw std::invalid_argument("Invalid projection height range");
    }

    cfg_ = config;
    initProbMap();

    posToGlobalIndex(cfg_.projection.z_max, projection_z_max_i_);
    posToGlobalIndex(cfg_.projection.z_min, projection_z_min_i_);

    // 初始化二维几何
    markAllDirtyColumns();
    updateProjection();
};

bool LocalMap::updateLocalMap(
    const PointCloud& cloud, const Vec3f& sensor_pos, const Vec3f& map_center_pos) {
    if (occupancy_buffer_.empty()) {
        throw std::logic_error("LocalMap is not initialized");
    }

    const bool has_updates = updateProbMap(cloud, sensor_pos, map_center_pos);

    // 即使基类因为滑窗而提前返回，这里仍会更新二维图。
    updateProjection();
    return has_updates;
}

LocalMap::ColumnStats LocalMap::scanColumn(int column_id) const {
    ColumnStats stats;
    const int width = SlidMap_Config.map_size_i.x();
    const int gx = local_map_bound_min_i_.x() + column_id % width;
    const int gy = local_map_bound_min_i_.y() + column_id / width;

    // 只读取当前滑窗内的体素，避免环形索引映射到其他高度。
    const int z_begin = std::max(projection_z_min_i_, local_map_bound_min_i_.z());
    const int z_end = std::min(projection_z_max_i_, local_map_bound_max_i_.z());
    Vec3i id_g(gx, gy, z_begin);
    for (std::int64_t z = z_begin; z <= z_end; ++z) {
        id_g.z() = static_cast<int>(z);
        const int hash_id = getHashIndexFromGlobalIndex(id_g);
        const GridType type = classifyProb(occupancy_buffer_[hash_id]);
        if (type == GridType::UNKNOW) {
            continue;
        }
        ++stats.observed_count;
        if (type == GridType::OCCUPIED) {
            // 自下而上扫描，第一次占据为最低层，最后一次为最高层。
            if (stats.occupied_count == 0) {
                stats.occupied_z_min = id_g.z();
            }
            stats.occupied_z_max = id_g.z();
            ++stats.occupied_count;
        }
    }

    if (stats.occupied_count > 0) {
        const int span = stats.occupied_z_max - stats.occupied_z_min;
        stats.height_delta = span * SlidMap_Config.resolution;
        // 连续 N 层占据有 N-1 个中心间隔，单层占据的比例约定为 1。
        stats.vertical_occupancy_ratio =
            span == 0 ? 1.0 : static_cast<double>(stats.occupied_count - 1) / span;
    }
    return stats;
}
Occupancy2D LocalMap::classifyColumn(const ColumnStats& stats) const {
    const auto& projection = cfg_.projection;
    if (stats.observed_count < projection.min_observed_voxels) {
        return Occupancy2D::UNKNOWN;
    }
    //判断为薄平面
    if (stats.occupied_count == 0 || stats.height_delta <= projection.surface_height_delta_max) {
        return Occupancy2D::FREE;
    }
    //判断为墙
    if (stats.height_delta >= projection.wall_height_delta_min &&
        stats.vertical_occupancy_ratio >= projection.wall_occupancy_ratio_min) {
        return Occupancy2D::OCCUPIED;
    }
    //判断为隧道
    if (stats.height_delta >= projection.tunnel_height_delta_min &&
        stats.height_delta <= projection.tunnel_height_delta_max &&
        stats.vertical_occupancy_ratio <= projection.tunnel_occupancy_ratio_max) {
        return Occupancy2D::FREE;
    }
    return Occupancy2D::OCCUPIED;
}

void LocalMap::updateProjection() {
    const int width = SlidMap_Config.map_size_i.x();
    const int height = SlidMap_Config.map_size_i.y();
    const double resolution = SlidMap_Config.resolution;
    const GridGeometry2D next_grid(width, height, resolution,
        local_map_bound_min_i_.x() * resolution, local_map_bound_min_i_.y() * resolution);

    const bool full_refresh = full_layer_refresh_required_ || !grid_.matches(next_grid, 0.0) ||
                              occupancy_2d_.size() != next_grid.cellCount() ||
                              column_stats_.size() != next_grid.cellCount();
    grid_ = next_grid;

    bool occupancy_changed = false;
    const auto update_column = [&](int id) {
        auto& stats = column_stats_[id];
        stats = scanColumn(id);
        const auto value = static_cast<int8_t>(classifyColumn(stats));
        occupancy_changed |= occupancy_2d_[id] != value;
        occupancy_2d_[id] = value;
    };

    if (full_refresh) {
        occupancy_2d_.resize(grid_.cellCount(), static_cast<int8_t>(Occupancy2D::UNKNOWN));
        column_stats_.resize(grid_.cellCount());
        for (int id = 0; id < width * height; ++id) {
            update_column(id);
        }
    } else {
        for (const int id : dirty_column_ids_) {
            update_column(id);
        }
    }

    if (full_refresh || occupancy_changed) {
        // 未知格暂按障碍源处理。
        esdf_.build_esdf(grid_, makeEsdfMask(occupancy_2d_, true));
    }
    for (const int id : dirty_column_ids_) {
        dirty_column_flags_[id] = 0;
    }
    dirty_column_ids_.clear();
    full_layer_refresh_required_ = false;
}

}
