#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "map_server/msg/grid_map.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "mas2027_nav_executor/environment/map_query.hpp"
#include "mas2027_nav_executor/environment/navigation_map_views.hpp"
#include "tf2/exceptions.h"

namespace mas2027_nav_executor {

// 上层固定本次调度所用的数据版本。算法只读这些对象，不访问地图生产器或 TF Buffer。
// 同一周期内规划和控制共享地图及双向变换，规划线程保留本次输入。
struct NavigationSnapshot {
    // Identity of the complete local/prior source context, not a transport packet revision.
    uint64_t map_source_id{0};
    std::string frame;
    NavigationMapViews maps;
    nav_msgs::msg::Odometry::ConstSharedPtr odometry;
    std::string global_frame;
    uint64_t local_revision{0};
    nav_grid::QueryPtr prior_query;
    nav_grid::QueryPtr local_map;
    std::optional<geometry_msgs::msg::TransformStamped> planning_to_prior;
    std::optional<geometry_msgs::msg::TransformStamped> prior_to_planning;

    const geometry_msgs::msg::TransformStamped& priorTransform() const {
        if (!planning_to_prior)
            throw tf2::LookupException("Planning input has no planning-to-prior-map transform");
        return *planning_to_prior;
    }
    const geometry_msgs::msg::TransformStamped& planningTransform() const {
        if (!prior_to_planning)
            throw tf2::LookupException("Planning input has no prior-map-to-planning transform");
        return *prior_to_planning;
    }
};

} // namespace mas2027_nav_executor
