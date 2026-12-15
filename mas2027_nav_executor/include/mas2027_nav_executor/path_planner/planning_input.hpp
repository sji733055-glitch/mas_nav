#pragma once
#include "mas2027_nav_executor/environment/navigation_snapshot.hpp"
#include "mas2027_nav_executor/common/trajectory_plan.hpp"

namespace mas2027_nav_executor {

// 任务目标和全局路径始终保留在静态地图坐标系中。
enum class PlanningAction { GLOBAL_AND_LOCAL, LOCAL_ONLY, ESCAPE };

struct PlanningRequest {
    NavigationSnapshot input;
    TrajectoryPlan::ConstPtr previous;
    geometry_msgs::msg::PoseStamped goal;
    uint64_t goal_id{0};
    uint64_t generation{0};
    uint64_t request_id{0};
    PlanningAction action{PlanningAction::GLOBAL_AND_LOCAL};
    Eigen::Vector2d escape_velocity{Eigen::Vector2d::Zero()};
};

} // namespace mas2027_nav_executor
