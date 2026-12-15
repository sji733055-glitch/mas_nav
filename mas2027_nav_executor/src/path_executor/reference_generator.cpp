#include "mas2027_nav_executor/path_executor/reference_generator.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace mas2027_nav_executor {

bool ReferenceGenerator::generate(const ExecutorInput& input, const State& current,
    const std::vector<double>& time_scales, std::vector<ReferencePoint>& reference,
    ExecutorOutput* diagnostics) {
    if (!input.plan || !input.plan->trajectory ||
        input.plan->trajectory->header.frame_id != params_.odom_frame ||
        input.plan->trajectory->cmds.empty() || !std::isfinite(current.x) ||
        !std::isfinite(current.y))
        return false;
    const auto& commands = input.plan->trajectory->cmds;
    if (indexed_.lock() != input.plan) {
        indexCommands(commands);
        indexed_ = input.plan;
        nearest_hint_ = 0;
    }
    nearest_hint_ = command_index_.nearest(current.x, current.y, nearest_hint_).index;
    if (!sampleReference(commands, input.plan->sample_dt_s, nearest_hint_, time_scales, reference))
        return false;
    const bool capped = applyGoalApproachCap(reference, commands,
        diagnostics ? &diagnostics->goal_approach_remaining_m : nullptr,
        diagnostics ? &diagnostics->goal_approach_allowed_speed : nullptr);
    if (diagnostics)
        diagnostics->goal_approach_capped = capped;
    applyClearanceSpeedCap(reference, effectiveClearanceThreshold(params_.collision_clearance),
        input.environment.obstacles.soft_current_cost.get());
    return true;
}

bool ReferenceGenerator::applyClearanceSpeedCap(std::vector<ReferencePoint>& reference,
    double base_clearance, const nav_grid::MapQueryInterface* obstacles) const {
    if (!params_.clearance_braking.valid() || !obstacles)
        return false;
    bool capped = false;
    for (auto& point : reference) {
        const double speed = point.vel.norm();
        if (!point.pos.allFinite() || !point.vel.allFinite() || speed <= 1e-6)
            continue;
        const auto clearance = obstacles->query(Eigen::Vector3d(point.pos.x(), point.pos.y(), 0.0));
        if (!clearance.ok || !std::isfinite(clearance.distance))
            continue;
        const double toward = obstacleApproachSpeed(
            point.vel.x(), point.vel.y(), clearance.gradient.x(), clearance.gradient.y());
        if (toward <= 1e-6)
            continue;
        const double allowed_toward = clearanceSpeedLimit(
            std::max(0.0, clearance.distance - base_clearance - kClearanceComparisonTolerance),
            params_.clearance_braking);
        if (toward > allowed_toward) {
            double vx = point.vel.x();
            double vy = point.vel.y();
            if (limitObstacleApproachVelocity(
                    vx, vy, clearance.gradient.x(), clearance.gradient.y(), allowed_toward)) {
                point.vel = Eigen::Vector2d(vx, vy);
            } else {
                // An unusable gradient cannot identify the wall tangent.
                point.vel *= allowed_toward / toward;
            }
            capped = true;
        }
    }
    return capped;
}

bool ReferenceGenerator::applyGoalApproachCap(std::vector<ReferencePoint>& reference,
    const std::vector<interfaces::msg::PositionCommand>& commands, double* remaining_out,
    double* allowed_out) const {
    if (remaining_out != nullptr) {
        *remaining_out = std::numeric_limits<double>::quiet_NaN();
    }
    if (allowed_out != nullptr) {
        *allowed_out = std::numeric_limits<double>::quiet_NaN();
    }
    if (!params_.goal_approach.valid() || reference.empty() || commands.size() < 2U) {
        return false;
    }

    // Geometry is shared by the primary and secondary references this tick.
    const auto& arc = command_arc_;
    const double total = arc.back();
    if (!(std::isfinite(total) && total > 1e-6)) {
        // 原地转向 / 纯对齐轨迹没有可减速的行程。
        return false;
    }

    bool capped = false;
    // 诊断值取第一个参考点（≈ 机器人当前所在处）：日志里最有用的是"离终点还剩
    // 多少米、此刻允许多快"，而不是预测窗末尾那个必然为 0 的剩余距离。
    double current_remaining = std::numeric_limits<double>::quiet_NaN();
    double current_allowed = std::numeric_limits<double>::quiet_NaN();
    size_t hint = nearest_hint_;
    for (auto& point : reference) {
        if (!point.pos.allFinite() || !point.vel.allFinite()) {
            continue;
        }
        const size_t nearest = command_index_.nearest(point.pos.x(), point.pos.y(), hint).index;
        hint = nearest;
        const double remaining = std::max(0.0, total - arc[nearest]);
        const double allowed = goalApproachSpeedLimit(remaining, params_.goal_approach);
        if (!std::isfinite(allowed)) {
            continue;
        }
        const double speed = point.vel.norm();
        if (speed > allowed) {
            // 只压速度，不改位置/航向：路径几何仍由 MINCO 决定，接近段只是更慢。
            point.vel *= allowed / speed;
            capped = true;
        }
        if (!std::isfinite(current_remaining)) {
            current_remaining = remaining;
            current_allowed = allowed;
        }
    }
    if (remaining_out != nullptr) {
        *remaining_out = current_remaining;
    }
    if (allowed_out != nullptr) {
        *allowed_out = current_allowed;
    }
    return capped;
}

void ReferenceGenerator::indexCommands(
    const std::vector<interfaces::msg::PositionCommand>& commands) {
    command_index_.build(commands.size(),
        [&](size_t i) { return Eigen::Vector2d(commands[i].position.x, commands[i].position.y); });
    if (params_.goal_approach.valid() && commands.size() >= 2U) {
        command_arc_.resize(commands.size());
        command_arc_[0] = 0.0;
        for (size_t i = 1; i < commands.size(); ++i) {
            const auto& previous = commands[i - 1U].position;
            const auto& point = commands[i].position;
            const double length = std::hypot(point.x - previous.x, point.y - previous.y);
            command_arc_[i] = command_arc_[i - 1U] + (std::isfinite(length) ? length : 0.0);
        }
    } else
        command_arc_.clear();
}

bool ReferenceGenerator::sampleReference(
    const std::vector<interfaces::msg::PositionCommand>& commands, double planner_dt,
    size_t nearest_index, const std::vector<double>& time_scales,
    std::vector<ReferencePoint>& reference) const {
    if (commands.empty() || config_.horizon <= 0 ||
        (time_scales.size() != 0U && time_scales.size() != static_cast<size_t>(config_.horizon))) {
        return false;
    }
    if (!std::isfinite(planner_dt) || planner_dt <= 0.0 || !std::isfinite(config_.dt) ||
        config_.dt <= 0.0 || !std::isfinite(params_.control_delay_s) ||
        params_.control_delay_s < 0.0) {
        return false;
    }
    for (const double scale : time_scales) {
        if (!std::isfinite(scale) || scale <= 0.0 || scale > 1.0) {
            return false;
        }
    }
    const double current_time =
        static_cast<double>(nearest_index) * planner_dt + params_.control_delay_s;
    double elapsed = 0.0;
    reference.clear();
    reference.reserve(static_cast<size_t>(config_.horizon));
    for (int step = 0; step < config_.horizon; ++step) {
        if (step > 0) {
            elapsed += config_.dt * (time_scales.empty() ? 1.0 : time_scales[step - 1]);
        }
        const double target_time = current_time + elapsed;
        const double index_float =
            std::clamp(target_time / planner_dt, 0.0, static_cast<double>(commands.size() - 1U));
        const size_t index = static_cast<size_t>(std::floor(index_float));
        const size_t next = std::min(index + 1U, commands.size() - 1U);
        const double alpha = index_float - static_cast<double>(index);
        const double dt = alpha * planner_dt;
        const auto& command = commands[index];
        ReferencePoint point;
        point.pos =
            Eigen::Vector2d(command.position.x, command.position.y) +
            Eigen::Vector2d(command.velocity.x, command.velocity.y) * dt +
            Eigen::Vector2d(command.acceleration.x, command.acceleration.y) * (0.5 * dt * dt) +
            Eigen::Vector2d(command.jerk.x, command.jerk.y) * (dt * dt * dt / 6.0);
        point.vel = Eigen::Vector2d(command.velocity.x, command.velocity.y) +
                    Eigen::Vector2d(command.acceleration.x, command.acceleration.y) * dt +
                    Eigen::Vector2d(command.jerk.x, command.jerk.y) * (0.5 * dt * dt);
        const double angle = commands[next].yaw - command.yaw;
        const double yaw_delta = std::atan2(std::sin(angle), std::cos(angle));
        point.yaw = command.yaw + alpha * yaw_delta;
        point.yaw_rate = command.yaw_dot + alpha * (commands[next].yaw_dot - command.yaw_dot);
        if (!time_scales.empty()) {
            // The MPC prediction still advances at config_.dt. Match feedforward
            // speed and yaw rate to the slowed position and heading references.
            point.vel *= time_scales[step];
            point.yaw_rate *= time_scales[step];
        }
        reference.push_back(point);
    }
    return true;
}

} // namespace mas2027_nav_executor
