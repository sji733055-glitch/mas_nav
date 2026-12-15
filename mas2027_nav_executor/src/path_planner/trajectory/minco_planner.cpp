// Corresponding header
#include "mas2027_nav_executor/path_planner/trajectory/minco_planner.hpp"
#include "mas2027_nav_executor/path_executor/monitoring/tracking_monitor.hpp"

#include "mas2027_nav_executor/path_planner/trajectory/odometry_velocity.hpp"
#include "mas2027_nav_executor/common/clearance_gate.hpp"
#include "mas2027_nav_executor/path_planner/trajectory/arc_length_speed_profile.hpp"
#include "mas2027_nav_executor/path_planner/trajectory/replan_continuity.hpp"
#include "mas2027_nav_executor/path_planner/trajectory/safe_path_prefix.hpp"

#include "tf2/utils.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <optional>
#include <utility>

namespace minco_planner {

using namespace color_text;

MincoPlanner::MincoPlanner(const rclcpp::Node::SharedPtr& node,
    const mas2027_nav_executor::NodeConfig& config,
    const mas2027_nav_executor::PlannerConfig& planner)
    : config_(planner), node_(node), logger_(node->get_logger()), output_frame_(config.odom_frame),
      motion_speed_limit_(config.max_speed), sample_dt_s_(1.0 / config.planner_frequency) {
    planner_perf_monitor_.configure(planner.performance, logger_);
    local_path_processor_ = std::make_unique<LocalPathProcessor>();
    local_path_processor_->configure(planner.lookahead_dist, planner.optimizer.max_vel,
        planner.optimizer.max_acc, planner.goal_tolerance, planner.collision_dist,
        planner.optimizer.safe_dist, logger_);
    local_path_processor_->setClearanceDetourEnabled(planner.clearance_detour_enable);
    local_path_processor_->setEscapeOptions(
        planner.escape_enable, planner.escape_min_length, planner.escape_buffer);
    safety_checker_ = std::make_unique<TrajectorySafetyChecker>();
    safety_checker_->configure(0.05, logger_);
    safe_corridor_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/nav_executor/debug/safe_corridor", rclcpp::QoS(1).transient_local());
    visualizer_ = std::make_unique<Visualizer>();
    visualizer_->configure(node, output_frame_);
    minco_optimizer_ = std::make_unique<MincoOptimizer>(planner.optimizer);
    corridor_gen_ = std::make_shared<SimpleCorridorGenerator>();
    corridor_gen_->setSafetyMargins(planner.corridor_radius, planner.extra_margin);
    backup_opt_ = std::make_unique<traj_opt::BackupTrajOpt>();
    yaw_opt_ = std::make_unique<traj_opt::YawTrajOpt>(planner.max_yaw_dot);
}

MincoPlanner::~MincoPlanner() {
    visualizer_->cleanup();
    planner_perf_monitor_.close();
}

void MincoPlanner::updateOptimizer(const MincoOptimizer::Config& optimizer) {
    config_.optimizer = optimizer;
    minco_optimizer_->setConfig(optimizer);
    local_path_processor_->updateLimits(
        optimizer.max_vel, optimizer.max_acc, config_.goal_tolerance);
}

bool MincoPlanner::generateEscape(const mas2027_nav_executor::PlanningRequest& request,
    mas2027_nav_executor::TrajectoryPlan& output) {
    const auto& odom = request.input.odometry;
    if (!odom || odom->header.frame_id != output_frame_)
        return false;
    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom->header;
    pose.pose = odom->pose.pose;
    visualizer_->publishRecoveryDebug(pose, request.escape_velocity, 0.5);
    pose.header.stamp = nowTime();
    output.trajectory =
        std::make_shared<const interfaces::msg::MpcPositionCommand>(utils::buildEscapeCommand(pose,
            request.escape_velocity, utils::quaternionToYaw(pose.pose.orientation),
            opt_trajectory_id_, pose.header, sample_dt_s_));
    output.sample_dt_s = sample_dt_s_;
    output.valid_until_s = rclcpp::Time(pose.header.stamp).seconds() + 0.5;
    return true;
}

bool MincoPlanner::planLocal(const mas2027_nav_executor::PlanningRequest& request,
    const mas2027_nav_executor::GlobalPath& local_route, double global_search_ms,
    mas2027_nav_executor::TrajectoryPlan& output) {
    const auto& input = request.input;
    const auto& query = input.maps.planner.hard_cost;
    if (!input.odometry || !query || local_route.size() < 2 ||
        input.odometry->header.frame_id != output_frame_ || input.frame != output_frame_)
        return false;
    if (!odom_ || odom_->header.stamp != input.odometry->header.stamp)
        planner_perf_monitor_.recordOdomCallback(nowTime(), input.odometry->header.stamp);
    odom_ = input.odometry;
    geometry_msgs::msg::PoseStamped current_pose;
    current_pose.header = odom_->header;
    current_pose.pose = odom_->pose.pose;
    seed_ = request.previous ? request.previous->seed : nullptr;
    if (!seed_)
        visualizer_->clearRecoveryDebug();
    minco_optimizer_->setMap(query);
    corridor_gen_->setMap(query);
    safety_checker_->setQuery(query);
    const bool record_perf = planner_perf_monitor_.detailedCsvEnabled();
    const auto replan_start =
        record_perf ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    std::optional<MincoPerfSample> perf;
    if (record_perf) {
        perf.emplace();
        perf->stamp_ros = nowTime().seconds();
        perf->stamp_steady_ns = PlannerPerformanceMonitor::steadyNowNs();
        perf->planner_mode = "PRIOR";
        perf->global_search_time_ms = global_search_ms;
    }
    auto finish = [&](bool success, const std::string& reason) {
        if (!success) {
            // 失败原因必须实车可读：不用
            // RCLCPP_WARN_THROTTLE，按时间节流会在失败密集时丢掉整片现场。
            ++replan_failure_total_;
            uint64_t& reason_count = replan_failure_counts_[reason];
            ++reason_count;
            const bool log_this =
                reason_count <=
                    static_cast<uint64_t>(std::max<int64_t>(0, config_.failure_log_first_n)) ||
                (config_.failure_log_every_n > 0 &&
                    reason_count % static_cast<uint64_t>(config_.failure_log_every_n) == 0);
            if (log_this) {
                RCLCPP_WARN(logger_,
                    "MINCO trajectory not published: %s (reason #%llu, total %llu)", reason.c_str(),
                    static_cast<unsigned long long>(reason_count),
                    static_cast<unsigned long long>(replan_failure_total_));
            }
            if (config_.failure_summary_every > 0 &&
                replan_failure_total_ % config_.failure_summary_every == 0) {
                std::string breakdown;
                for (const auto& entry : replan_failure_counts_) {
                    if (!breakdown.empty())
                        breakdown += " ";
                    breakdown += entry.first + "=" + std::to_string(entry.second);
                }
                RCLCPP_WARN(logger_, "MINCO failure summary: total=%llu [%s]",
                    static_cast<unsigned long long>(replan_failure_total_), breakdown.c_str());
            }
        }
        if (perf) {
            perf->success = success;
            perf->failure_reason = success ? "NONE" : reason;
            perf->total_replan_time_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - replan_start)
                                             .count();
            {
                if (last_minco_perf_stamp_ns_ > 0 &&
                    perf->stamp_steady_ns > last_minco_perf_stamp_ns_) {
                    const double dt_sec =
                        static_cast<double>(perf->stamp_steady_ns - last_minco_perf_stamp_ns_) *
                        1.0e-9;
                    if (dt_sec > 1.0e-9) {
                        perf->planner_hz = 1.0 / dt_sec;
                    }
                }
                last_minco_perf_stamp_ns_ = perf->stamp_steady_ns;
            }
            planner_perf_monitor_.recordPlannerSample(*perf);
        }
        return success;
    };

    const auto& terminal = local_route.back().pose;
    Eigen::Vector3d global_goal(terminal.position.x, terminal.position.y, 0.0);
    double goal_yaw = utils::quaternionToYaw(terminal.orientation);
    const auto seed = local_path_processor_->buildSeed(
        local_route, current_pose, query, config_.boundary_margin, config_.boundary_sample_step);
    if (visualizer_) {
        if (!seed.dense_path.empty()) {
            visualizer_->updateLocalEndPoint(seed.dense_path.back(), seed.local_end_is_goal);
        } else {
            visualizer_->clearLocalEndPoint();
        }
    }
    if (!seed.valid) {
        // 局部种子无效 = 还没进优化器就失败，与 validateTrajectory 的 COLLISION
        // 分开命名以便定位瓶颈。
        return finish(false,
            seed.repair_rejected ? "LOCAL_SEED_REJECTED_AFTER_REPAIR" : "LOCAL_SEED_INVALID");
    }
    std::vector<Eigen::Vector3d> sparse_path = seed.sparse_waypoints;
    const bool local_end_is_goal = seed.local_end_is_goal;
    const bool stop_at_local_end = seed.stop_at_local_end;

    std_msgs::msg::Header header_msg;
    header_msg.frame_id = output_frame_;
    header_msg.stamp = nowTime();

    auto state = determinePlanningState(current_pose.pose, sparse_path);

    // 5. Prepare start state.
    Eigen::Matrix3d start_state;
    vec_Vec3f shifted_waypoints;
    VecDf shifted_durations;
    bool has_shifted_seed = false;
    if (state == PlanningState::HOT_START) {
        const double now = nowTime().seconds() + 0.005; // small buffer
        const auto& last_traj_snapshot = seed_->position;
        const double t_dur = now - last_traj_snapshot.start_WT;
        prepareHotStart(current_pose.pose, t_dur, start_state);
        {
            traj_opt::Trajectory remain;
            const double total = last_traj_snapshot.getTotalDuration();
            if (std::isfinite(t_dur) && t_dur > 0.0 && total > t_dur + 1e-3 &&
                last_traj_snapshot.getPartialTrajectoryByTime(t_dur, total, remain)) {
                shifted_waypoints = remain.getWaypoints();
                shifted_durations = remain.getDurations();
                has_shifted_seed = (!shifted_waypoints.empty() && shifted_durations.size() > 0);
            }
        }
    } else {
        prepareColdStart(current_pose.pose, start_state, sparse_path);
        // Avoid reusing stale warm-start guesses.
        minco_optimizer_->setInitPsAndTs(vec_Vec3f{}, VecDf{});
    }
    // P1b: If the robot is inside an obstacle (ESDF dist < 0), project the
    // start position to the nearest free space along the ESDF gradient.
    if (safety_checker_) {
        constexpr double kMargin = 0.05;
        Eigen::Vector3d start_pos = start_state.col(0);
        if (safety_checker_->projectOutOfObstacle(start_pos, kMargin)) {
            start_state.col(0) = start_pos;
        }
    }

    // 6. Generate backup trajectory (safety).
    traj_opt::Trajectory backup_traj = generateBackupTraj(start_state);

    // 7. Prepare MINCO optimization.
    traj_opt::Trajectory opt_traj;
    Eigen::Matrix3d end_state;
    end_state.setZero();
    end_state.col(0) = sparse_path.back();

    // 滑窗末端不是终点，不能设零末速度，否则会在 局部图
    // 边缘反复刹停；只在到终点或被封死时要求零速。
    const double dist_to_goal = (end_state.col(0) - global_goal).head<2>().norm();
    const double amax = std::max(0.0, config_.optimizer.max_acc);
    const bool command_stop = local_end_is_goal || stop_at_local_end;
    const auto end_velocity_for = [&](const Eigen::Matrix3d& candidate_start) -> Eigen::Vector3d {
        if (command_stop)
            return Eigen::Vector3d::Zero();
        const double v_curr = std::max(0.0, candidate_start.col(1).head<2>().norm());
        Eigen::Vector3d tangent(1.0, 0.0, 0.0);
        if (sparse_path.size() >= 2) {
            tangent = sparse_path.back() - sparse_path[sparse_path.size() - 2];
            tangent.z() = 0.0;
            const double n = tangent.head<2>().norm();
            if (n > 0.1) {
                tangent /= n;
            } else {
                tangent = Eigen::Vector3d(1.0, 0.0, 0.0);
            }
        }
        const double v_max_kinematic =
            std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * amax * dist_to_goal));
        double local_end_vmax = config_.optimizer.max_vel;
        if (sparse_path.size() >= 3) {
            local_end_vmax =
                utils::LimitLocalVel(sparse_path, sparse_path.size() - 3, config_.optimizer.max_vel,
                    config_.optimizer.turn_angle_deadzone, config_.optimizer.turn_angle_saturation,
                    config_.optimizer.min_turn_vel, config_.optimizer.decay_power);
        }
        const double v_cmd =
            std::min({config_.optimizer.max_vel, v_max_kinematic, dist_to_goal, local_end_vmax});
        return tangent * v_cmd;
    };
    end_state.col(1) = end_velocity_for(start_state);

    // Remove near-start redundant points from sparse_path.
    while (sparse_path.size() > 2) {
        if ((sparse_path[1] - start_state.col(0)).norm() < 0.2) {
            const Eigen::Vector3d incoming = sparse_path[1] - start_state.col(0);
            const Eigen::Vector3d outgoing = sparse_path[2] - sparse_path[1];
            // Preserve nearby turns so seed simplification does not cut corners.
            if (incoming.norm() > 1e-6 && outgoing.norm() > 1e-6 &&
                incoming.normalized().dot(outgoing.normalized()) < 0.995)
                break;
            sparse_path.erase(sparse_path.begin() + 1);
        } else {
            break;
        }
    }

    // 7.5 Initial guess Ps/Ts for optimizer (all cases).
    const int N = static_cast<int>(sparse_path.size()) - 1;
    const bool used_shifted_prefix =
        state == PlanningState::HOT_START && has_shifted_seed &&
        config_.replan_continuity_time_s > 0.0 && N > 1 &&
        mas2027_nav_executor::selectReplanContinuityPrefix(sparse_path, shifted_waypoints,
            shifted_durations, config_.replan_continuity_time_s) > 0;
    VecDf local_vmaxs(N);
    if (N > 0) {
        vec_Vec3f init_ps;
        VecDf init_ts(N);
        PTAllocation(sparse_path, start_state, command_stop, state, has_shifted_seed,
            shifted_waypoints, shifted_durations, init_ps, init_ts, local_vmaxs);

        minco_optimizer_->setInitPsAndTs(init_ps, init_ts);
    }

    // 8. Optimize.
    const auto opt_start_steady =
        record_perf ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    if (perf) {
        perf->local_search_time_ms =
            std::chrono::duration<double, std::milli>(opt_start_steady - replan_start).count();
    }
    auto opt_start_time = nowTime().seconds();
    double final_cost = config_.optimizer.two_stage_enable
                            ? minco_optimizer_->optimizeTwoStage(
                                  sparse_path, start_state, end_state, local_vmaxs, opt_traj)
                            : minco_optimizer_->optimize(
                                  sparse_path, start_state, end_state, local_vmaxs, opt_traj);
    const int initial_optimizer_code = minco_optimizer_->lastReturnCode();
    bool validation_ok = std::isfinite(final_cost) &&
                         validateTrajectory(opt_traj, end_state.col(0), seed.dense_path);
    Eigen::Vector3d measured_velocity = Eigen::Vector3d::Zero();
    if (!validation_ok && state == PlanningState::HOT_START)
        measured_velocity = getCurrentSpeed();
    const bool inherited_state_mismatch =
        (measured_velocity - start_state.col(1)).head<2>().norm() > 0.15 || used_shifted_prefix;
    if (!validation_ok && state == PlanningState::HOT_START && measured_velocity.allFinite() &&
        (!std::isfinite(final_cost) || inherited_state_mismatch)) {
        // A shifted prefix may no longer match a rerouted path. More importantly,
        // the old trajectory's predicted velocity/acceleration can differ from
        // odometry after a collision gate or heading hold has stopped translation.
        // Retry once with this cycle's path and measured velocity. The candidate
        // still passes the complete trajectory validation before publication.
        Eigen::Matrix3d measured_start = start_state;
        measured_start.col(1) = measured_velocity;
        measured_start.col(2).setZero();
        Eigen::Matrix3d measured_end = end_state;
        measured_end.col(1) = end_velocity_for(measured_start);
        vec_Vec3f fresh_points;
        VecDf fresh_times(N);
        VecDf fresh_vmaxs(N);
        PTAllocation(sparse_path, measured_start, command_stop, PlanningState::COLD_START, false,
            vec_Vec3f{}, VecDf{}, fresh_points, fresh_times, fresh_vmaxs);
        minco_optimizer_->setInitPsAndTs(fresh_points, fresh_times);
        traj_opt::Trajectory retry_traj;
        const double retry_cost = config_.optimizer.two_stage_enable
                                      ? minco_optimizer_->optimizeTwoStage(sparse_path,
                                            measured_start, measured_end, fresh_vmaxs, retry_traj)
                                      : minco_optimizer_->optimize(sparse_path, measured_start,
                                            measured_end, fresh_vmaxs, retry_traj);
        if (std::isfinite(retry_cost)) {
            final_cost = retry_cost;
            opt_traj = std::move(retry_traj);
            start_state = measured_start;
            end_state = measured_end;
            state = PlanningState::COLD_START;
            validation_ok = validateTrajectory(opt_traj, end_state.col(0), seed.dense_path);
            if (validation_ok)
                RCLCPP_INFO_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
                    "[MincoPlanner] Measured-velocity path seed "
                    "recovered a failed hot-start candidate "
                    "(initial_code=%d shifted_prefix=%s)",
                    initial_optimizer_code, used_shifted_prefix ? "true" : "false");
        }
    }
    if (perf) {
        perf->optimizer_time_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - opt_start_steady)
                                      .count();
    }

    // const double max_allowed_cost = 6000.0;
    // if (!std::isfinite(final_cost) || final_cost > max_allowed_cost) {
    if (!std::isfinite(final_cost)) {
        // RCLCPP_WARN(logger_,
        //   "[MincoPlanner] Rejecting new trajectory! Cost (%.2f) exceeds limit
        //   (%.2f).", final_cost, max_allowed_cost);

        if (visualizer_) {
            visualizer_->clearCandidateTrajectory("OPTIMIZER_FAILED");
        }

        if (seed_ &&
            nowSeconds() <= seed_->position.start_WT + seed_->position.getTotalDuration()) {
            RCLCPP_WARN(logger_,
                "[MincoPlanner] Optimization failed (initial_code=%d retry_code=%d); "
                "keeping the previous unexpired trajectory",
                initial_optimizer_code, minco_optimizer_->lastReturnCode());
        }
        return finish(false, "OPTIMIZER_FAILED");
    }

    auto opt_end_time = nowTime().seconds();
    double opt_duration = opt_end_time - opt_start_time;
    std::cout << GREEN << "[MincoPlanner] Minco optimization time: " << opt_duration << " seconds, "
              << "cost: " << final_cost << RESET << std::endl;

    // 8.5 Quality gating (hard validation) before publishing.
    if (visualizer_) {
        visualizer_->updateCandidateTrajectory(opt_traj, opt_duration, validation_ok,
            validation_ok ? "NONE" : last_validation_failure_reason_);
    }

    if (!validation_ok) {
        std::cout << RED << "[MincoPlanner] Trajectory validation failed! Rejecting." << RESET
                  << std::endl;
        // 被拒的只是候选轨迹；旧轨迹若仍在执行，由执行前指令门逐周期检查。
        return finish(false, last_validation_failure_reason_);
    }

    double fallback_yaw = 0.0;
    if (start_state.col(1).head<2>().norm() > 1e-3) {
        fallback_yaw = std::atan2(start_state.col(1).y(), start_state.col(1).x());
    } else {
        fallback_yaw = getCurrentYawFromOdom();
    }

    if (sparse_path.size() >= 2) {
        const Eigen::Vector2d tail_dir =
            (sparse_path.back() - sparse_path[sparse_path.size() - 2]).head<2>();
        if (tail_dir.norm() > 0.1) {
            goal_yaw = std::atan2(tail_dir.y(), tail_dir.x());
        } else {
            goal_yaw = getCurrentYawFromOdom();
        }
    } else {
        goal_yaw = getCurrentYawFromOdom();
    }

    traj_opt::Trajectory yaw_traj;
    if (config_.use_yaw_opt) {
        const bool yaw_success =
            optimizeYaw(start_state, opt_traj, yaw_traj, state, current_pose.pose, goal_yaw);
        if (!yaw_success) {
            std::cout << YELLOW
                      << "[MincoPlanner] Yaw optimization failed. Falling back to "
                         "constant yaw trajectory."
                      << RESET << std::endl;

            Eigen::MatrixXd cMat(3, 6);
            cMat.setZero();
            cMat(0, 5) = std::isfinite(fallback_yaw) ? fallback_yaw : 0.0;
            const double yaw_dur = std::max(0.02, opt_traj.getTotalDuration());
            yaw_traj.clear();
            yaw_traj.emplace_back(yaw_dur, cMat);
            yaw_traj.start_WT = opt_traj.start_WT;
        }
    } else {
        Eigen::MatrixXd cMat(3, 6);
        cMat.setZero();
        cMat(0, 5) = std::isfinite(fallback_yaw) ? fallback_yaw : 0.0;
        const double yaw_dur = std::max(0.02, opt_traj.getTotalDuration());
        yaw_traj.clear();
        yaw_traj.emplace_back(yaw_dur, cMat);
        yaw_traj.start_WT = opt_traj.start_WT;
    }

    // 9. Build a candidate. The task manager decides whether to accept it.
    const double t_step = sample_dt_s_;
    const double intervals = std::ceil(opt_traj.getTotalDuration() / t_step);
    if (!std::isfinite(intervals) || intervals < 1.0 ||
        intervals >= std::numeric_limits<int>::max())
        return finish(false, "INVALID_SAMPLE_COUNT");
    const int steps = static_cast<int>(intervals) + 1;

    output.trajectory =
        std::make_shared<const interfaces::msg::MpcPositionCommand>(utils::buildOptimizedTrajectory(
            opt_traj, yaw_traj, opt_trajectory_id_, header_msg, steps, t_step));

    if (visualizer_) {
        nav_msgs::msg::Path astar_path_msg;
        astar_path_msg.header = header_msg;
        astar_path_msg.poses = local_route;
        visualizer_->update(sparse_path, backup_traj, opt_traj, opt_duration, astar_path_msg);
    }

    // 候选种子随结果返回；被取消、超时或未接纳的轨迹不能影响下次规划。
    auto candidate = std::make_shared<MincoSeed>();
    candidate->position = std::move(opt_traj);
    candidate->yaw = std::move(yaw_traj);
    candidate->position.start_WT = rclcpp::Time(header_msg.stamp).seconds();
    candidate->yaw.start_WT = candidate->position.start_WT;
    output.valid_until_s = candidate->position.start_WT + candidate->position.getTotalDuration();
    output.sample_dt_s = t_step;
    output.seed = std::move(candidate);
    return finish(true, "NONE");
}

void MincoPlanner::PTAllocation(const std::vector<Eigen::Vector3d>& sparse_path,
    const Eigen::Matrix3d& start_state, bool goal_reached, PlanningState state,
    bool has_shifted_seed, const vec_Vec3f& shifted_waypoints, const VecDf& shifted_durations,
    vec_Vec3f& init_ps, VecDf& init_ts, VecDf& local_vmaxs) const {
    const int N = static_cast<int>(sparse_path.size()) - 1;
    if (N <= 0) {
        init_ps.clear();
        init_ts.resize(0);
        local_vmaxs.resize(0);
        return;
    }

    const double global_vmax =
        std::min(motion_speed_limit_, std::max(0.0, config_.optimizer.max_vel));
    const double amax = std::max(1e-3, config_.optimizer.max_acc);
    const double kMinSegTime = 0.1;
    const double kBrakeSafety = 1.2;
    // 预留的刹车余量同样按实测刹车能力算：用 amax 会把余量算短，滚窗 subgoal
    // 之前来不及收速。
    const double brake_capability =
        (config_.goal_approach.deceleration > 1e-3) ? config_.goal_approach.deceleration : amax;
    const double max_brake_dist = (global_vmax * global_vmax) / (2.0 * brake_capability);

    local_vmaxs.resize(N);
    local_vmaxs.setConstant(global_vmax);
    init_ts.resize(N);

    init_ps.clear();
    init_ps.reserve(static_cast<size_t>(std::max(0, N - 1)));
    int copyPs = 0;
    if (state == PlanningState::HOT_START && has_shifted_seed &&
        config_.replan_continuity_time_s > 0.0 && N > 1) {
        copyPs = mas2027_nav_executor::selectReplanContinuityPrefix(
            sparse_path, shifted_waypoints, shifted_durations, config_.replan_continuity_time_s);
    }
    for (int j = 0; j < copyPs; ++j) {
        init_ps.emplace_back(shifted_waypoints[static_cast<size_t>(j + 1)]);
    }
    for (int j = copyPs; j < (N - 1); ++j) {
        init_ps.emplace_back(sparse_path[static_cast<size_t>(j + 1)]);
    }

    std::vector<double> seg_len(static_cast<size_t>(N), 0.0);
    for (int i = 0; i < N; ++i) {
        const double dis =
            (sparse_path[static_cast<size_t>(i + 1)] - sparse_path[static_cast<size_t>(i)])
                .head<2>()
                .norm();
        seg_len[static_cast<size_t>(i)] = (std::isfinite(dis) && dis > 0.0) ? dis : 0.0;
    }

    std::vector<double> remain_after(static_cast<size_t>(N), 0.0);
    for (int i = N - 2; i >= 0; --i) {
        remain_after[static_cast<size_t>(i)] =
            remain_after[static_cast<size_t>(i + 1)] + seg_len[static_cast<size_t>(i + 1)];
    }

    std::vector<double> local_vmax_vec(static_cast<size_t>(N), global_vmax);
    for (int i = 0; i < N - 1; ++i) {
        local_vmax_vec[static_cast<size_t>(i)] = utils::LimitLocalVel(sparse_path, i, global_vmax,
            config_.optimizer.turn_angle_deadzone, config_.optimizer.turn_angle_saturation,
            config_.optimizer.min_turn_vel, config_.optimizer.decay_power);
    }
    // 目标接近减速带：按"从该段起点到局部终点的剩余弧长"封顶，用实测刹车
    // 能力而不是 max_acceleration。只在局部终点就是停车点时生效；滚窗
    // subgoal 不是停车点，不能把速度压成爬行。
    if (goal_reached && config_.goal_approach.deceleration > 1e-3) {
        for (int i = 0; i < N; ++i) {
            const double remaining =
                seg_len[static_cast<size_t>(i)] + remain_after[static_cast<size_t>(i)];
            const double allowed =
                mas2027_nav_executor::goalApproachSpeedLimit(remaining, config_.goal_approach);
            if (std::isfinite(allowed)) {
                local_vmax_vec[static_cast<size_t>(i)] =
                    std::min(local_vmax_vec[static_cast<size_t>(i)], allowed);
            }
        }
        RCLCPP_INFO_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
            "[MincoPlanner] Goal-approach speed cap active: "
            "remaining %.2f m -> allowed %.2f m/s "
            "(decel=%.2f m/s^2, floor=%.2f m/s)",
            seg_len.front() + remain_after.front(), local_vmax_vec.front(),
            config_.goal_approach.deceleration, config_.goal_approach.min_speed);
    }
    utils::VelPropogation(seg_len, amax, local_vmax_vec);
    for (int i = 0; i < N; ++i) {
        local_vmaxs(i) = local_vmax_vec[static_cast<size_t>(i)];
    }

    double v_curr = start_state.col(1).head<2>().norm();
    if (!std::isfinite(v_curr) || v_curr < 0.0) {
        v_curr = 0.0;
    }

    // 反向刹车余量一律用真实刹车能力；`max_acceleration` 只留给加速段。
    const double brake_deceleration =
        (config_.goal_approach.deceleration > 1e-3) ? config_.goal_approach.deceleration : amax;

    std::vector<double> profile_speeds, profile_times;
    if (mas2027_nav_executor::buildArcLengthSpeedProfile(seg_len, local_vmax_vec, v_curr,
            goal_reached, amax, brake_deceleration, profile_speeds, profile_times)) {
        for (int i = 0; i < N; ++i)
            init_ts(i) = profile_times[static_cast<size_t>(i)];
    } else {
        // Preserve the prior conservative seed when the measured start velocity
        // cannot be connected to the available braking distance.
        const double local_goal_remain = goal_reached ? 0.0 : max_brake_dist;
        for (int i = 0; i < N; ++i) {
            const bool is_last = (i == N - 1);
            const double L = seg_len[static_cast<size_t>(i)];
            const double remain = remain_after[static_cast<size_t>(i)] + local_goal_remain;
            if (L <= 1e-6) {
                init_ts(i) = kMinSegTime;
                continue;
            }
            if (is_last && goal_reached) {
                // 停车段同样按真实刹车能力给时间，不能用 amax（5 m/s²）。
                const double t_stop = v_curr / brake_deceleration;
                const double t_dist = L / std::max(v_curr, 0.1);
                init_ts(i) = std::max({kMinSegTime, t_dist, kBrakeSafety * t_stop});
                v_curr = 0.0;
                continue;
            }
            const double local_vmax = local_vmax_vec[static_cast<size_t>(i)];
            const double v_next = utils::ComputeNextSpeed(v_curr, L, remain, amax, local_vmax);
            init_ts(i) =
                utils::ComputeSegmentTime(L, v_curr, v_next, local_vmax, amax, kMinSegTime);
            v_curr = v_next;
        }
    }

    if (state == PlanningState::HOT_START && has_shifted_seed && copyPs > 0) {
        const int oldN = std::min(copyPs, static_cast<int>(shifted_durations.size()));
        for (int i = 0; i < oldN; ++i) {
            const double t_seed = shifted_durations(i);
            if (std::isfinite(t_seed) && t_seed > 0.02) {
                init_ts(i) = std::max(init_ts(i), t_seed);
            }
        }
    }
}

MincoPlanner::PlanningState MincoPlanner::determinePlanningState(
    const geometry_msgs::msg::Pose& start_pose, const std::vector<Eigen::Vector3d>& new_path) {
    if (!seed_) {
        return PlanningState::COLD_START;
    }

    double now = nowTime().seconds() + 0.005;
    double t_dur = now - seed_->position.start_WT;
    if (t_dur <= 0.0 || t_dur >= seed_->position.getTotalDuration()) {
        std::cout << YELLOW
                  << "[MincoPlanner] Hot Start Rejected: Invalid time duration (t_dur=" << t_dur
                  << "s)" << RESET << std::endl;
        return PlanningState::COLD_START;
    }

    Eigen::Vector3d current_pos(start_pose.position.x, start_pose.position.y, 0.0);
    Eigen::Vector3d pred_pos = seed_->position.getPos(t_dur);
    Eigen::Vector3d pred_vel = seed_->position.getVel(t_dur);
    Eigen::Vector3d current_speed = getCurrentSpeed();
    const auto deviation = mas2027_nav_executor::TrackingMonitor::measureDeviation(
        current_pos, current_speed, pred_pos, pred_vel);
    const double tracking_error = deviation.position_error_m;
    double dynamic_error_threshold = 1.0 + 0.5 * current_speed.head<2>().norm();
    const double vel_error = deviation.velocity_error_m_s;
    // 跟踪 / 速度误差大时仍保持 HOT_START，避免 20 Hz
    // 重复丢掉热启动种子；不安全轨迹仍由净空门拒绝。
    if (tracking_error > dynamic_error_threshold) {
        std::cout << YELLOW << "[MincoPlanner] Large tracking error (" << tracking_error
                  << "m); keeping HOT_START for trajectory continuity." << RESET << std::endl;
        return PlanningState::HOT_START;
    }

    if (vel_error > 1.0) {
        std::cout << YELLOW << "[MincoPlanner] Large velocity error (" << vel_error
                  << "m/s); keeping HOT_START for trajectory continuity." << RESET << std::endl;
        return PlanningState::HOT_START;
    }

    if (new_path.size() >= 2) {
        Eigen::Vector3d pred_vel = seed_->position.getVel(t_dur);
        if (pred_vel.norm() > 0.1) {
            Eigen::Vector3d path_dir = (new_path[1] - new_path[0]).normalized();
            Eigen::Vector3d vel_dir = pred_vel.normalized();
            double dot = vel_dir.dot(path_dir);

            if (dot < 0.5) {
                std::cout << YELLOW
                          << "[MincoPlanner] Hot Start Rejected: Direction mismatch (dot=" << dot
                          << ", angle=" << std::acos(dot) * 180.0 / M_PI << " deg)" << RESET
                          << std::endl;
                return PlanningState::COLD_START;
            }
        }
    }

    return PlanningState::HOT_START;
}

void MincoPlanner::prepareColdStart(const geometry_msgs::msg::Pose& start_pose,
    Eigen::Matrix3d& start_state, const std::vector<Eigen::Vector3d>& sparse_path) {
    start_state.setZero();
    start_state.col(0) = Eigen::Vector3d(start_pose.position.x, start_pose.position.y, 0.0);
    (void)sparse_path;
    Eigen::Vector3d real_speed = getCurrentSpeed();
    start_state.col(1) = real_speed;
}

void MincoPlanner::prepareHotStart(
    const geometry_msgs::msg::Pose& start_pose, double t_dur, Eigen::Matrix3d& start_state) {
    start_state.setZero();
    // start_state.col(0) = seed_->position.getPos(t_dur);
    start_state.col(0) = Eigen::Vector3d(start_pose.position.x, start_pose.position.y, 0.0);
    start_state.col(1) = seed_->position.getVel(t_dur);
    // Eigen::Vector3d real_speed = getCurrentSpeed();
    start_state.col(2) = seed_->position.getAcc(t_dur);
}

bool MincoPlanner::optimizeYaw(const Eigen::Matrix3d& start_state,
    const traj_opt::Trajectory& pos_traj, traj_opt::Trajectory& out_yaw_traj, PlanningState state,
    const geometry_msgs::msg::Pose& current_pose, double goal_yaw) {
    (void)current_pose;

    if (!yaw_opt_) {
        return false;
    }

    const double pos_dur = pos_traj.getTotalDuration();
    if (!(std::isfinite(pos_dur) && pos_dur > 1e-6)) {
        return false;
    }

    Eigen::Vector4d init_yaw_state = Eigen::Vector4d::Zero();
    Eigen::Vector4d goal_yaw_state = Eigen::Vector4d::Zero();

    bool use_hot_seed = false;
    if (state == PlanningState::HOT_START) {
        if (seed_) {
            const double t_dur = nowSeconds() - seed_->position.start_WT;
            const double yaw_dur = seed_->yaw.getTotalDuration();
            if (std::isfinite(t_dur) && std::isfinite(yaw_dur) && yaw_dur > 1e-6 && t_dur >= 0.0) {
                const double sample_t = std::min(t_dur, yaw_dur);
                init_yaw_state(0) = seed_->yaw.getPos(sample_t)(0);
                init_yaw_state(1) = seed_->yaw.getVel(sample_t)(0);
                use_hot_seed = true;
            }
        }
    }

    if (!use_hot_seed) {
        if (start_state.col(1).head<2>().norm() > 0.1) {
            init_yaw_state(0) = std::atan2(start_state.col(1).y(), start_state.col(1).x());
        } else {
            init_yaw_state(0) = getCurrentYawFromOdom();
        }
        init_yaw_state(1) = 0.0;
    }

    if (!std::isfinite(goal_yaw)) {
        goal_yaw = init_yaw_state(0);
    }
    const double yaw_err =
        std::atan2(std::sin(goal_yaw - init_yaw_state(0)), std::cos(goal_yaw - init_yaw_state(0)));
    goal_yaw_state(0) = init_yaw_state(0) + yaw_err;
    goal_yaw_state(1) = 0.0;

    return yaw_opt_->optimize(
        init_yaw_state, goal_yaw_state, pos_traj, out_yaw_traj, 5, false, true);
}

// -----------------------------------------------------------------------------
// 5) Helpers / callbacks / getters
// -----------------------------------------------------------------------------

bool MincoPlanner::validateTrajectory(const traj_opt::Trajectory& traj,
    const Eigen::Vector3d& expected_end_pos, const std::vector<Eigen::Vector3d>& reference_path) {
    last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
    constexpr double kDt = 0.05;
    constexpr double kSevereScale = 1.5;

    const double dur = traj.getTotalDuration();
    if (!(std::isfinite(dur) && dur > 1e-6)) {
        std::cout << YELLOW << "[MincoPlanner] validateTrajectory: invalid duration." << RESET
                  << std::endl;
        last_validation_failure_reason_ = "OPTIMIZER_FAILED";
        return false;
    }

    const double vmax = config_.optimizer.max_vel;
    const double amax = config_.optimizer.max_acc;
    if (!(std::isfinite(vmax) && std::isfinite(amax) && vmax > 1e-6 && amax > 1e-6)) {
        std::cout << YELLOW << "[MincoPlanner] validateTrajectory: invalid vmax/amax config."
                  << RESET << std::endl;
        last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
        return false;
    }

    const double vmax_severe = kSevereScale * vmax;
    const double amax_severe = kSevereScale * amax;

    // 1) Dynamic feasibility (severe violation gate).
    for (double t = 0.0; t <= dur; t += kDt) {
        const Eigen::Vector3d v = traj.getVel(t);
        const Eigen::Vector3d a = traj.getAcc(t);
        if (!(v.allFinite() && a.allFinite())) {
            std::cout << YELLOW << "[MincoPlanner] validateTrajectory: non-finite v/a." << RESET
                      << std::endl;
            last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
            return false;
        }
        if (v.norm() > vmax_severe || a.norm() > amax_severe) {
            // 打印 t/dur 分清成因：t=0 是起点自带大加速度，t>0 才是优化超限；dur
            // 过小说明轨迹退化。
            std::cout << YELLOW << "[MincoPlanner] validateTrajectory: severe dynamics violation."
                      << " t=" << t << "/" << dur << " |v|=" << v.norm()
                      << " (limit=" << vmax_severe << ")" << ", |a|=" << a.norm()
                      << " (limit=" << amax_severe << ")" << RESET << std::endl;
            last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
            return false;
        }
    }

    // 2) Goal reachability.
    const Eigen::Vector3d end_pos = traj.getPos(dur);
    if (!end_pos.allFinite()) {
        std::cout << YELLOW << "[MincoPlanner] validateTrajectory: non-finite end position."
                  << RESET << std::endl;
        last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
        return false;
    }

    const double goal_err = (end_pos - expected_end_pos).norm();
    if (!(std::isfinite(goal_err) && goal_err <= config_.goal_tolerance)) {
        std::cout << YELLOW
                  << "[MincoPlanner] validateTrajectory: goal not reached. err=" << goal_err
                  << " tol=" << config_.goal_tolerance << RESET << std::endl;
        last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
        return false;
    }

    // 3) Collision safety.
    if (!checkCollision(traj)) {
        std::cout << YELLOW << "[MincoPlanner] validateTrajectory: collision detected." << RESET
                  << std::endl;
        last_validation_failure_reason_ = "COLLISION";
        return false;
    }

    return true;
}

bool MincoPlanner::checkCollision(const traj_opt::Trajectory& traj) {
    if (!safety_checker_) {
        return false;
    }

    const double dur = traj.getTotalDuration();
    if (!(std::isfinite(dur) && dur > 1e-6)) {
        return true;
    }

    // 发布前唯一一道轨迹净空检查；执行侧会在每个控制周期再检查当前指令。
    return safety_checker_->checkTrajectory(traj,
        mas2027_nav_executor::effectiveClearanceThreshold(config_.collision_dist),
        config_.collision_dist);
}

void MincoPlanner::publishSafeCorridorBox(const PolyhedronH& poly) {
    if (!safe_corridor_pub_ || poly.rows() < 6 || poly.cols() < 4) {
        return;
    }

    // 盒子轴对齐，6 行依次为 x/y/z 上下界（n·p < d）：负法向给下界
    // d=-min，正法向给上界 d=max。
    const double x_min = -poly(0, 3);
    const double x_max = poly(1, 3);
    const double y_min = -poly(2, 3);
    const double y_max = poly(3, 3);
    const double z_min = -poly(4, 3);
    const double z_max = poly(5, 3);
    if (!(x_min <= x_max && y_min <= y_max && z_min <= z_max)) {
        return;
    }

    visualization_msgs::msg::MarkerArray arr;

    visualization_msgs::msg::Marker box;
    box.header.stamp = nowTime();
    box.header.frame_id = output_frame_;
    box.ns = "safe_corridor";
    box.id = 0;
    box.type = visualization_msgs::msg::Marker::LINE_LIST;
    box.action = visualization_msgs::msg::Marker::ADD;
    box.pose.orientation.w = 1.0;
    box.scale.x = 0.03; // 线宽
    box.color.r = 0.0f;
    box.color.g = 1.0f;
    box.color.b = 1.0f;
    box.color.a = 0.9f;

    const Eigen::Vector3d corner[8] = {{x_min, y_min, z_min}, {x_max, y_min, z_min},
        {x_max, y_max, z_min}, {x_min, y_max, z_min}, {x_min, y_min, z_max}, {x_max, y_min, z_max},
        {x_max, y_max, z_max}, {x_min, y_max, z_max}};
    static const int kEdges[12][2] = {// 12 条棱：底面 / 顶面 / 竖棱各 4 条
        {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6},
        {3, 7}};
    box.points.reserve(24);
    for (const auto& edge : kEdges) {
        for (const int index : edge) {
            geometry_msgs::msg::Point p;
            p.x = corner[index].x();
            p.y = corner[index].y();
            p.z = corner[index].z();
            box.points.push_back(p);
        }
    }
    arr.markers.push_back(box);

    // 半边长标注：与 corridor.robot_radius / corridor.extra_margin
    // 对照可判断盒子为什么这么大。
    visualization_msgs::msg::Marker label;
    label.header = box.header;
    label.ns = "safe_corridor";
    label.id = 1;
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.orientation.w = 1.0;
    label.pose.position.x = 0.5 * (x_min + x_max);
    label.pose.position.y = 0.5 * (y_min + y_max);
    label.pose.position.z = z_max + 0.3;
    label.scale.z = 0.35;
    label.color = box.color;
    const double half_size = 0.5 * std::max({x_max - x_min, y_max - y_min, z_max - z_min});
    char text[64] = {};
    std::snprintf(text, sizeof(text), "SFC half=%.2f m", half_size);
    label.text = text;
    arr.markers.push_back(label);

    safe_corridor_pub_->publish(arr);
}

traj_opt::Trajectory MincoPlanner::generateBackupTraj(const Eigen::Matrix3d& start_state) {
    auto make_stop_traj = [&start_state]() -> traj_opt::Trajectory {
        traj_opt::Trajectory stop_traj;
        const Eigen::Vector3d p = start_state.col(0);

        Eigen::MatrixXd cMat(3, 6);
        cMat.setZero();
        cMat.col(5) = p;

        // Two very short constant pieces ("2 points" semantics).
        stop_traj.emplace_back(0.2, cMat);
        stop_traj.emplace_back(0.2, cMat);
        return stop_traj;
    };

    if (!corridor_gen_ || !backup_opt_) {
        std::cout << RED << "[MincoPlanner] Backup optimizer not initialized!" << RESET
                  << std::endl;
        return make_stop_traj();
    }

    // Step 1: Generate SFC (safe box).
    auto safe_poly = corridor_gen_->generateSafeBox(start_state.col(0), 1.0);

    // 调试可视化：把本次生成的安全盒发到
    // RViz，纯发布、不影响喂给备份优化器的约束。
    publishSafeCorridorBox(safe_poly);

    // Step 2: Setup backup optimizer.
    backup_opt_->setInitState(start_state);
    backup_opt_->setStopConstraints();
    backup_opt_->setPolygons({safe_poly});

    // Step 3: Optimize.
    traj_opt::Trajectory backup_traj;
    bool success = backup_opt_->optimize(backup_traj);

    // Step 4: Return.
    if (success) {
        return backup_traj;
    }

    std::cout << RED
              << "[MincoPlanner] Backup trajectory optimization failed, fallback "
                 "to stop."
              << RESET << std::endl;
    return make_stop_traj();
}

rclcpp::Time MincoPlanner::nowTime() const {
    const auto node = node_.lock();
    return node ? node->now() : rclcpp::Clock().now();
}

double MincoPlanner::nowSeconds() const {
    return nowTime().seconds();
}

Eigen::Vector3d MincoPlanner::getCurrentSpeed() const {
    return mas2027_nav_executor::odometryVelocityInPlanningFrame(*odom_);
}

double MincoPlanner::getCurrentYawFromOdom() const {
    return utils::quaternionToYaw(odom_->pose.pose.orientation);
}

} // namespace minco_planner
