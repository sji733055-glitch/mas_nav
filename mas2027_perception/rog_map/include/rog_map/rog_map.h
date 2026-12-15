/**
* This file is part of ROG-Map
*
* Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
* Developed by Yunfan REN <renyf at connect dot hku dot hk>
* for more information see <https://github.com/hku-mars/ROG-Map>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* ROG-Map is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ROG-Map is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include <limits>

#include <rog_map/prob_map.h>
#include <rog_map/field_layer.hpp>
#include <rog_map/map_query_interface.hpp>
#include <rog_map/performance_monitor.hpp>
#include <rog_map/projection_layer.hpp>
#include <rog_map/query_adapter.hpp>
#include <rog_map/rog_map_core/common_lib.hpp>
#include <super_utils/type_utils.hpp>

namespace rog_map {
using namespace std;
using super_utils::RobotState;

typedef pcl::PointXYZI PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZIN;

// 每帧主线：三维概率占据 -> 二维柱投影 -> 可选距离场 -> 只读快照。
// ROS 订阅、线程和可视化由 ROGMapROS 管理。
class ROGMap : public ProbMap {
    virtual const double getSystemWalltimeNow() = 0;

public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    explicit ROGMap() = default;

    void init();

    ~ROGMap() override = default;

    rog_map::Config getMapConfig() const {
        return cfg_;
    }

    void probMapPosToGlobalIndex(const Vec3f& pos, Vec3i& id_g) const {
        this->posToGlobalIndex(pos, id_g);
    }

    void probMapGlobalIndexToPos(const Vec3i& id_g, Vec3f& pos) const {
        this->globalIndexToPos(id_g, pos);
    }

    void infMapPosToGlobalIndex(const Vec3f& pos, Vec3i& id_g) const {
        inf_map_->infMapPosToGlobalIndex(pos, id_g);
    }

    void infMapGlobalIndexToPos(const Vec3i& id_g, Vec3f& pos) const {
        inf_map_->infMapGlobalIndexToPos(id_g, pos);
    }

    void updateMap(const PointCloud& cloud, const Pose& pose);

    RobotState getRobotState() const;

    std::shared_ptr<MapQueryInterface> getQueryInterface() const {
        return query_;
    }

protected:
    std::shared_ptr<ProjectionLayer> layer_;
    std::shared_ptr<DynamicLayer> field_;
    std::shared_ptr<QueryAdapter> query_;
    std::unique_ptr<PerformanceMonitor> performance_monitor_;
    uint64_t projection_sequence_{0};
    uint64_t mask_sequence_{0};
    uint64_t snapshot_sequence_{0};
    double last_field_update_time_{-std::numeric_limits<double>::infinity()};
    /// 上一次走全量重投影的时间戳；配合 cfg_.dirty_full_period_s 做周期性兜底。
    double last_full_refresh_time_{-std::numeric_limits<double>::infinity()};
    uint64_t field_sequence_{0};
    double last_field_stamp_{0.0};
    bool field_stale_{true};

    void updateMapInternal(const PointCloud& cloud, const Pose& pose);

    // 投影更新：组装配置、合并脏列、扫描体素、刷新二维分类。
    void refreshLayers();
    ColumnStats scanColumn(const Vec3i& start, int z_max,
        const std::vector<double>& z_positions, const std::vector<int>& z_hash_deltas) const;
    void updateProjectionStats();
    void refreshField(bool layer_updated, bool mask_changed);

    void refreshQuery();

    void updateRobotState(const Pose& pose);

    RobotState robot_state_;
};
}
