#include "mas2027_nav_executor/path_executor/path_executor.hpp"

#include "mas2027_nav_executor/common/clearance_gate.hpp"
#include "mas2027_nav_executor/path_executor/monitoring/command_safety.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mas2027_nav_executor {

PathExecutor::PathExecutor(const MPCConfig& config, const PathExecutorParams& params)
    : config_(config), params_(params),
      tracking_monitor_({params.odom_timeout_s, params.trajectory_timeout_s}),
      generator_(config, params), solver_(std::make_unique<MpcSolver>(config)) {
    MPCConfig effective_config = config_;
    if (std::isfinite(params_.max_speed)) {
        const double limit = params_.max_speed;
        effective_config.vx_min = std::max(effective_config.vx_min, -limit);
        effective_config.vx_max = std::min(effective_config.vx_max, limit);
        effective_config.vy_min = std::max(effective_config.vy_min, -limit);
        effective_config.vy_max = std::min(effective_config.vy_max, limit);
    }
    if (std::isfinite(params_.max_acceleration)) {
        const double limit = params_.max_acceleration;
        effective_config.ax_min = std::max(effective_config.ax_min, -limit);
        effective_config.ax_max = std::min(effective_config.ax_max, limit);
        effective_config.ay_min = std::max(effective_config.ay_min, -limit);
        effective_config.ay_max = std::min(effective_config.ay_max, limit);
    }
    solver_->setConfig(effective_config);
}

ExecutorOutput PathExecutor::computeCommand(const ExecutorInput& input) {
    const auto& environment = input.environment;
    const auto& obstacles = environment.obstacles.soft_current_cost;
    last_safety_detail_ = {};
    ExecutorOutput output;
    const auto input_report = tracking_monitor_.checkInput(input);
    if (!input_report.ready()) {
        solver_->resetLastControl();
        output.status = input_report.status;
        return output;
    }
    const double yaw = tf2::getYaw(input.odom->pose.pose.orientation);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    State current;
    current.x = input.odom->pose.pose.position.x;
    current.y = input.odom->pose.pose.position.y;
    current.yaw = yaw;
    current.vx = c * input.odom->twist.twist.linear.x - s * input.odom->twist.twist.linear.y;
    current.vy = s * input.odom->twist.twist.linear.x + c * input.odom->twist.twist.linear.y;
    current.omega = input.odom->twist.twist.angular.z;

    const auto state_report =
        tracking_monitor_.checkState(Eigen::Vector3d(current.x, current.y, current.yaw),
            Eigen::Vector3d(current.vx, current.vy, current.omega));
    if (!state_report.ready()) {
        solver_->resetLastControl();
        output.status = state_report.status;
        return output;
    }

    // 被打断（轨迹过期/参考/求解/安全门否决）时不清零加速度锚点，而是锚到实测车速：清零会让恢复
    // 被 |u_0| <= a_max·dt 限死而急刹、再逐拍爬回；锚实测车速后 (v_cmd-v_actual)/dt 才是真加速度。
    const auto anchor_to_measured = [this, &current]() {
        solver_->setLastControl(Eigen::Vector3d(current.vx, current.vy, current.omega));
    };

    const auto trajectory_report = tracking_monitor_.checkTrajectory(input);
    if (!trajectory_report.ready()) {
        anchor_to_measured();
        output.status = trajectory_report.status;
        return output;
    }

    if (environment.frame != params_.odom_frame) {
        anchor_to_measured();
        output.status = ExecutorStatus::REFERENCE_FAILED;
        return output;
    }

    if (!environment.obstacles.hard_route_cost || !obstacles) {
        anchor_to_measured();
        output.status = ExecutorStatus::DYNAMIC_BLOCKED;
        last_safety_detail_ = {"map_view_missing", 0.0, 0.0};
        return output;
    }
    const double map_age = std::abs(input.stamp.seconds() - obstacles->snapshotStampSeconds());
    if (!std::isfinite(map_age) || map_age > params_.local_map_timeout_s) {
        anchor_to_measured();
        output.status = ExecutorStatus::DYNAMIC_BLOCKED;
        last_safety_detail_ = {"local_map_stale", map_age, params_.local_map_timeout_s};
        return output;
    }
    const ObstacleSampler obstacle_sampler = [map = obstacles](
                                                 const Eigen::Vector2d& position, double) {
        const auto q = map->query({position.x(), position.y(), 0.0});
        return ObstacleSample{q.ok, q.distance, q.gradient.head<2>()};
    };

    auto& reference = reference_buffer_;
    if (!generator_.generate(input, current, {}, reference, &output)) {
        anchor_to_measured();
        output.status = ExecutorStatus::REFERENCE_FAILED;
        return output;
    }
    const double command_base_clearance = effectiveClearanceThreshold(params_.collision_clearance);
    // Keep the previous published control as the acceleration anchor for both
    // solves. The provisional QP must not change the second QP's constraints.
    const Eigen::Vector3d previous_control = solver_->getLastControl();
    Control control;
    auto& predicted = prediction_buffer_;
    const bool secondary_enabled =
        params_.secondary_reference_enable && params_.secondary_reference_angle_enable;
    if (!solver_->solve(current, reference, control, secondary_enabled ? &predicted : nullptr,
            obstacle_sampler)) {
        anchor_to_measured();
        output.status = ExecutorStatus::SOLVER_FAILED;
        return output;
    }
    const auto record_obstacle_cost = [&] {
        output.soft_obstacle_cost = solver_->lastObstacleCost();
        output.soft_obstacle_min_distance = solver_->lastObstacleDistance();
        output.soft_obstacle_iterations = solver_->lastObstacleIterations();
    };
    record_obstacle_cost();
    if (secondary_enabled && predicted.size() == reference.size() + 1U) {
        auto& time_scales = time_scales_buffer_;
        time_scales.assign(reference.size(), 1.0);
        bool resample = false;
        constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;
        const double trigger_cos =
            std::cos(params_.secondary_reference_angle_deg * 3.14159265358979323846 / 180.0);
        double max_angle_deg = 0.0;
        for (size_t step = 0U; step < reference.size(); ++step) {
            const Eigen::Vector2d desired = reference[step].vel;
            const Eigen::Vector2d planned((predicted[step + 1U].x - predicted[step].x) / config_.dt,
                (predicted[step + 1U].y - predicted[step].y) / config_.dt);
            if (desired.allFinite() && planned.allFinite() && desired.norm() > 0.05 &&
                planned.norm() > 0.05) {
                const double cosine =
                    std::clamp(planned.dot(desired) / (planned.norm() * desired.norm()), -1.0, 1.0);
                max_angle_deg = std::max(max_angle_deg, std::acos(cosine) * kRadiansToDegrees);
                if (params_.secondary_reference_angle_enable && cosine < trigger_cos) {
                    time_scales[step] =
                        std::max(params_.secondary_reference_min_time_scale, cosine);
                    resample = true;
                }
            }
        }
        output.secondary_reference_max_angle_deg = max_angle_deg;
        if (resample) {
            auto& slower_reference = slower_reference_buffer_;
            if (generator_.generate(input, current, time_scales, slower_reference)) {
                output.secondary_reference_applied = true;
                output.secondary_reference_min_time_scale =
                    *std::min_element(time_scales.begin(), time_scales.end());
                solver_->setLastControl(previous_control);
                Control refined_control;
                const auto solve_start = std::chrono::steady_clock::now();
                const bool refined_ok = solver_->solve(
                    current, slower_reference, refined_control, nullptr, obstacle_sampler);
                output.secondary_reference_solve_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - solve_start)
                                                          .count();
                if (refined_ok) {
                    control = refined_control;
                    record_obstacle_cost();
                    output.secondary_reference_solve_ok = true;
                } else {
                    // The first feasible QP remains available if resampling is infeasible.
                    output.secondary_reference_solve_ok = false;
                    solver_->setLastControl(Eigen::Vector3d(control.vx, control.vy, control.omega));
                }
            }
        }
    }
    if (std::isfinite(params_.max_speed)) {
        const double speed = std::hypot(control.vx, control.vy);
        if (speed > params_.max_speed) {
            const double scale = params_.max_speed / speed;
            control.vx *= scale;
            control.vy *= scale;
            solver_->setLastControl(Eigen::Vector3d(control.vx, control.vy, control.omega));
        }
    }

    // Bound the actual instruction as well as the MPC reference. A low ESDF
    // value at the end of the *unscaled* command horizon must not force the
    // current command to zero when a slower command would stop short of it.
    // Check the horizon again at each candidate speed; the command gate below
    // still performs its independent final safety check.
    if (params_.clearance_braking.valid() && obstacles) {
        const double speed = std::hypot(control.vx, control.vy);
        if (speed > 1e-6) {
            const double horizon = std::max(config_.dt, 0.35);
            const int steps = std::max(1, static_cast<int>(std::ceil(horizon / config_.dt)));
            double limiting_distance = std::numeric_limits<double>::quiet_NaN();
            const auto braking_safe = [&](double vx, double vy, double* limiting,
                                          Eigen::Vector2d* gradient, double* allowed_toward) {
                for (int i = 0; i <= steps; ++i) {
                    const double t = horizon * static_cast<double>(i) / steps;
                    const auto clearance = obstacles->query(
                        Eigen::Vector3d(current.x + t * vx, current.y + t * vy, 0.0));
                    if (!clearance.ok || !std::isfinite(clearance.distance))
                        continue;
                    const double toward = obstacleApproachSpeed(
                        vx, vy, clearance.gradient.x(), clearance.gradient.y());
                    if (toward <= 1e-6)
                        continue;
                    const double allowed = clearanceSpeedLimit(
                        std::max(0.0, clearance.distance - command_base_clearance -
                                          kClearanceComparisonTolerance),
                        params_.clearance_braking);
                    if (toward > allowed) {
                        if (limiting)
                            *limiting = clearance.distance;
                        if (gradient)
                            *gradient = clearance.gradient.head<2>();
                        if (allowed_toward)
                            *allowed_toward = allowed;
                        return false;
                    }
                }
                return true;
            };
            Eigen::Vector2d gradient = Eigen::Vector2d::Zero();
            double allowed_toward = 0.0;
            if (!braking_safe(
                    control.vx, control.vy, &limiting_distance, &gradient, &allowed_toward)) {
                double candidate_vx = control.vx;
                double candidate_vy = control.vy;
                bool projected = false;
                for (int iteration = 0; iteration < 8; ++iteration) {
                    if (!limitObstacleApproachVelocity(candidate_vx, candidate_vy, gradient.x(),
                            gradient.y(), allowed_toward)) {
                        break;
                    }
                    projected = true;
                    if (braking_safe(
                            candidate_vx, candidate_vy, nullptr, &gradient, &allowed_toward)) {
                        break;
                    }
                }
                // Conflicting walls or a discontinuous field may leave no projected
                // command that passes the whole horizon. Fall back to the existing
                // scalar search; the final command gate still checks every output.
                if (!projected ||
                    !braking_safe(candidate_vx, candidate_vy, nullptr, nullptr, nullptr)) {
                    candidate_vx = control.vx;
                    candidate_vy = control.vy;
                    double safe_scale = 0.0;
                    double unsafe_scale = 1.0;
                    for (int iteration = 0; iteration < 10; ++iteration) {
                        const double middle = 0.5 * (safe_scale + unsafe_scale);
                        if (braking_safe(middle * control.vx, middle * control.vy, nullptr, nullptr,
                                nullptr)) {
                            safe_scale = middle;
                        } else {
                            unsafe_scale = middle;
                        }
                    }
                    candidate_vx *= safe_scale;
                    candidate_vy *= safe_scale;
                }
                control.vx = candidate_vx;
                control.vy = candidate_vy;
                output.clearance_braking_capped = true;
                output.clearance_braking_distance_m = limiting_distance;
                output.clearance_braking_allowed_speed = std::hypot(control.vx, control.vy);
                solver_->setLastControl(Eigen::Vector3d(control.vx, control.vy, control.omega));
            }
        }
    }

    CommandSafetyDetail safety_detail;
    output.status =
        checkCommandSafety(environment, params_.collision_clearance, params_.local_map_timeout_s,
            config_.dt, current, control, input.stamp, &safety_detail, params_.clearance_braking);
    last_safety_detail_ = safety_detail;
    if (output.status != ExecutorStatus::PUBLISHED) {
        anchor_to_measured();
        return output;
    }

    if (std::hypot(control.vx, control.vy) >= params_.deadzone_speed) {
        // MPC 和碰撞检查在 odom 中完成。按本周期 base_link 航向反向旋转一次，
        // /cmd_vel 与 /nav_executor/chassis_cmd 复用相同的平移分量。
        output.command.linear.x = c * control.vx + s * control.vy;
        output.command.linear.y = -s * control.vx + c * control.vy;
    }
    output.command.angular.z = std::clamp(control.omega, config_.omega_min, config_.omega_max);
    output.status = ExecutorStatus::PUBLISHED;
    return output;
}

} // namespace mas2027_nav_executor
