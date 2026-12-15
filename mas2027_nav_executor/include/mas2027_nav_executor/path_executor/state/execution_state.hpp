#pragma once

#include <cstdint>
#include <limits>

#include "geometry_msgs/msg/twist.hpp"
#include "mas2027_nav_executor/common/trajectory_plan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/time.hpp"
#include "mas2027_nav_executor/path_executor/state/execution_environment.hpp"

namespace mas2027_nav_executor {

// 随雷达旋转的导航参考系。里程计的子坐标系和两个速度输出共用此约定。
inline constexpr char kCommandFrame[] = "base_link";

enum class ExecutorStatus : uint8_t {
    PUBLISHED,
    WAITING_INPUT,
    TRAJECTORY_STALE,
    REFERENCE_FAILED,
    SOLVER_FAILED,
    MAP_UNAVAILABLE,
    DYNAMIC_BLOCKED,
};

struct ExecutorInput {
    TrajectoryPlan::ConstPtr plan;
    nav_msgs::msg::Odometry::ConstSharedPtr odom;
    bool allow_motion{false};
    rclcpp::Time stamp;
    ExecutionEnvironment environment;
};

struct ExecutorOutput {
    geometry_msgs::msg::Twist command; // kCommandFrame
    ExecutorStatus status{ExecutorStatus::WAITING_INPUT};
    // Secondary-reference diagnostics for field logs. These do not alter the
    // published Twist and are intentionally kept separate from the command.
    double soft_obstacle_cost{0.0};
    double soft_obstacle_min_distance{0.0};
    int soft_obstacle_iterations{0};
    bool secondary_reference_applied{false};
    bool secondary_reference_solve_ok{true};
    double secondary_reference_max_angle_deg{0.0};
    double secondary_reference_min_time_scale{1.0};
    double secondary_reference_solve_ms{0.0};
    // Goal-approach diagnostics: whether the measured-braking speed envelope
    // actually capped the MPC reference this tick, and how much room was left
    // to the trajectory end.
    bool goal_approach_capped{false};
    double goal_approach_remaining_m{std::numeric_limits<double>::quiet_NaN()};
    double goal_approach_allowed_speed{std::numeric_limits<double>::quiet_NaN()};
    bool clearance_braking_capped{false};
    double clearance_braking_distance_m{std::numeric_limits<double>::quiet_NaN()};
    double clearance_braking_allowed_speed{std::numeric_limits<double>::quiet_NaN()};
};

} // namespace mas2027_nav_executor
