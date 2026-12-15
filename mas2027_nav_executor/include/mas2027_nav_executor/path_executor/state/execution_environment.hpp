#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "mas2027_nav_executor/environment/navigation_snapshot.hpp"
#include "mas2027_nav_executor/environment/navigation_map_views.hpp"

namespace mas2027_nav_executor {

// 每个控制周期单独固定环境版本；限速、MPC 参考处理与最终命令门共用此快照。
// 查询接口只读，其底层 GridMap 由接入层固定，不随实时地图更新。
struct ExecutionEnvironment {
    // Identity of the complete local/prior source context, not a transport packet revision.
    uint64_t map_source_id{0};
    std::string frame;
    std::string global_frame;
    FollowerObstacleView obstacles;
    std::optional<geometry_msgs::msg::TransformStamped> planning_to_prior;

    static ExecutionEnvironment fromSnapshot(const NavigationSnapshot& snapshot) {
        return {snapshot.map_source_id, snapshot.frame, snapshot.global_frame,
            snapshot.maps.follower, snapshot.planning_to_prior};
    }
};

} // namespace mas2027_nav_executor
