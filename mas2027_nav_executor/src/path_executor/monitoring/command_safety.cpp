#include "mas2027_nav_executor/path_executor/monitoring/command_safety.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "mas2027_nav_executor/common/clearance_gate.hpp"

namespace mas2027_nav_executor {

ExecutorStatus checkCommandSafety(const ExecutionEnvironment& environment,
    double collision_clearance, double local_map_timeout_s, double dt, const State& current,
    const Control& control, const rclcpp::Time& stamp, CommandSafetyDetail* detail,
    const ClearanceBrakingParams& braking) {
    auto reject = [detail](ExecutorStatus status, const char* reason, double value = 0.0,
                      double threshold = 0.0) {
        if (detail) {
            detail->reason = reason;
            detail->value = value;
            detail->threshold = threshold;
        }
        return status;
    };
    const auto& prior = environment.global_frame;
    const auto& local_query = environment.obstacles.soft_current_cost;
    if (prior.empty() || !local_query) {
        return reject(ExecutorStatus::MAP_UNAVAILABLE, "grid_or_frame_missing");
    }
    const double local_stamp_s = local_query->snapshotStampSeconds();
    const double local_age_s = std::isfinite(local_stamp_s)
                                   ? std::abs(stamp.seconds() - local_stamp_s)
                                   : std::numeric_limits<double>::infinity();
    if (!std::isfinite(local_age_s) || local_age_s > local_map_timeout_s) {
        return reject(
            ExecutorStatus::DYNAMIC_BLOCKED, "local_map_stale", local_age_s, local_map_timeout_s);
    }
    if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(current.x) || !std::isfinite(current.y) ||
        !std::isfinite(control.vx) || !std::isfinite(control.vy) || !std::isfinite(control.omega)) {
        return reject(ExecutorStatus::DYNAMIC_BLOCKED, "invalid_command");
    }
    const double horizon = std::max(dt, 0.35);
    if (!environment.planning_to_prior || environment.planning_to_prior->header.frame_id != prior ||
        environment.planning_to_prior->child_frame_id != environment.frame) {
        return reject(ExecutorStatus::MAP_UNAVAILABLE, "tf_unavailable");
    }
    // 净空判据与规划侧发布前整条轨迹检查一致：近场半径取车体安全半径
    // collision_clearance。
    // 场内不比实测净空更差即可，出近场必须满足该阈值；否则贴墙停下会让指令在 t=0
    // 被否决。 有效阈值须减掉 ESDF 抖动余量 kEsdfJitterTolerance，与发布门同值。
    const double effective_clearance = effectiveClearanceThreshold(collision_clearance);
    const auto current_clearance = local_query->query(Eigen::Vector3d(current.x, current.y, 0.0));
    const ClearanceRequirement clearance_gate = makeClearanceRequirement(
        effective_clearance, collision_clearance, current_clearance.distance, current_clearance.ok);
    const double travel_speed = std::hypot(control.vx, control.vy);
    const int command_steps = std::max(1, static_cast<int>(std::ceil(horizon / dt)));
    for (int i = 0; i <= command_steps; ++i) {
        const double t = horizon * i / command_steps;
        const Eigen::Vector3d odom_point(
            current.x + t * control.vx, current.y + t * control.vy, 0.0);
        const auto clearance = local_query->query(odom_point);
        const double toward_obstacle = obstacleApproachSpeed(
            control.vx, control.vy, clearance.gradient.x(), clearance.gradient.y());
        // Near-field relaxation is only for escaping an already tight pose. It
        // must not reduce the footprint requirement while driving toward a wall.
        double base_required = braking.valid() && toward_obstacle > 1e-3
                                   ? effective_clearance
                                   : clearance_gate.requiredAt(t * travel_speed);
        // Below the physical floor, permit only a command that increases ESDF
        // distance. Near-field relaxation must not authorize sliding along a wall
        // while already inside the requested body gap.
        if (braking.valid() && current_clearance.ok &&
            current_clearance.distance < effective_clearance) {
            const double escape_rate =
                control.vx * clearance.gradient.x() + control.vy * clearance.gradient.y();
            if (!(std::isfinite(escape_rate) && escape_rate > 1e-3)) {
                base_required = std::max(base_required, effective_clearance);
            }
        }
        const double required = base_required + brakingClearance(toward_obstacle, braking);
        const bool clearance_ok =
            clearance.ok && clearance.distance + kClearanceComparisonTolerance >= required;
        if (!clearance_ok) {
            return reject(ExecutorStatus::DYNAMIC_BLOCKED,
                clearance.ok ? "clearance" : "clearance_out_of_map", clearance.distance, required);
        }
    }
    return reject(ExecutorStatus::PUBLISHED, "none");
}

} // namespace mas2027_nav_executor
