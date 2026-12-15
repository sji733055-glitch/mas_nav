#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "mas2027_nav_executor/path_executor/mpc/mpc_types.hpp"
#include "mas2027_nav_executor/common/clearance_gate.hpp"
#include "mas2027_nav_executor/common/goal_approach.hpp"
#include "mas2027_nav_executor/task_manager/recovery/recovery_behaivor.hpp"
#include "minco_core/performance/planner_performance_monitor.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace minco_planner {
struct OptimizerConfig {
    double safe_dist{0.3};
    double max_vel{5.0};
    double max_acc{5.0};
    double turn_angle_deadzone{0.174};
    double turn_angle_saturation{1.57};
    double min_turn_vel{1.0};
    double decay_power{2.0};

    double rho{0.01};
    double smooth_eps{0.01};

    Eigen::VectorXd magnitudeBounds{Eigen::Vector3d(safe_dist, max_vel, max_acc)};
    Eigen::VectorXd penaltyWeights{
        (Eigen::VectorXd(5) << 1000.0, 1000.0, 10000.0, 1000.0, 100.0).finished()};
    int integral_res{16};
    double opt_accuracy{1e-4};

    bool print_optimizer_log{true};

    // Two-stage optimizer: PRE shapes the trajectory, FINELY refines it with
    // direction-aware ESDF gradients. The cold/hot-start boundary state is
    // unchanged; stage 2 reuses stage 1 as its initial guess.
    bool two_stage_enable{false};
    double stage1_time_balance_weight{10.0};
    double stage1_time_balance_ratio{0.10};
    bool stage2_directional_gradient_enable{true};
};
} // namespace minco_planner

namespace mas2027_nav_executor {

enum class ParameterAccess { Startup, Tunable };

// 与 map_server 一样，配置对象提供默认值，按前缀声明并读取覆盖值。
template <typename NodeT> auto parameterLoader(const NodeT& node, const std::string& prefix) {
    return [node, prefix](const std::string& key, auto& value,
               ParameterAccess access = ParameterAccess::Startup) {
        const auto name = prefix + "." + key;
        if (!node->has_parameter(name)) {
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = access == ParameterAccess::Startup;
            node->declare_parameter(name, rclcpp::ParameterValue(value), descriptor);
        }
        if (!node->get_parameter(name, value))
            throw std::invalid_argument("Cannot load " + name);
    };
}

struct NodeConfig {
    std::string map_frame{"map"}, odom_frame{"odom"};
    std::string global_map_sub{"/global_map"}, local_map_sub{"/local_map"};
    std::string odom_sub{"/Odometry"}, goal_sub{"/goal_pose"};
    std::string trajectory_pub{"/opt_path"}, cmd_vel_pub{"/cmd_vel"};
    std::string chassis_cmd_pub{"/nav_executor/chassis_cmd"};
    int chassis_mode{4};
    double control_rate_hz{20.0}, planner_frequency{20.0};
    double trajectory_timeout_s{0.6}, odom_timeout_s{0.5}, local_map_timeout_s{0.5};
    double max_speed{3.0}, max_acceleration{4.0};

    template <typename NodeT> void loadFromRosNode(const NodeT& node, const std::string& prefix) {
        auto load = parameterLoader(node, prefix);
        std::string source = "prior";
        load("map_source", source);
        load("frames.map", map_frame);
        load("frames.odom", odom_frame);
        load("topics.global_map_sub", global_map_sub);
        load("topics.local_map_sub", local_map_sub);
        load("topics.odom_sub", odom_sub);
        load("topics.goal_sub", goal_sub);
        load("topics.trajectory_pub", trajectory_pub);
        load("topics.cmd_vel_pub", cmd_vel_pub);
        load("topics.chassis_cmd_pub", chassis_cmd_pub);
        load("chassis_mode", chassis_mode);
        load("control_rate_hz", control_rate_hz);
        load("planner_frequency", planner_frequency);
        load("trajectory_timeout_s", trajectory_timeout_s);
        load("odom_timeout_s", odom_timeout_s);
        load("local_map_timeout_s", local_map_timeout_s);
        load("max_speed", max_speed);
        load("max_acceleration", max_acceleration);
        if (source != "prior")
            throw std::invalid_argument(prefix + ".map_source must be prior");
        if (map_frame.empty() || odom_frame.empty() || global_map_sub.empty() ||
            local_map_sub.empty() || local_map_sub == global_map_sub)
            throw std::invalid_argument(
                prefix + " requires frame names and distinct global/local topics");
        if (chassis_mode < 0 || chassis_mode > 255)
            throw std::invalid_argument(prefix + ".chassis_mode must be in [0,255]");
        for (double value : {control_rate_hz, planner_frequency, trajectory_timeout_s,
                 odom_timeout_s, local_map_timeout_s, max_speed, max_acceleration})
            if (!std::isfinite(value) || value <= 0.0)
                throw std::invalid_argument(
                    prefix + " rates, timeouts and motion limits must be finite and positive");
        if (control_rate_hz > 1.0e9 ||
            1.0e9 / control_rate_hz >= std::numeric_limits<int64_t>::max() ||
            !std::isfinite(1.0 / planner_frequency) ||
            planner_frequency > std::numeric_limits<int>::max() / 2.0)
            throw std::invalid_argument(
                prefix + " control or trajectory sampling period is not representable");
    }
};

struct TrackingConfig {
    MPCConfig mpc;
    double control_delay_s{0.05}, deadzone_speed{0.02};
    bool secondary_reference_enable{false}, secondary_reference_angle_enable{true};
    double secondary_reference_angle_deg{20.0}, secondary_reference_min_time_scale{0.35};

    template <typename NodeT> void loadFromRosNode(const NodeT& node, const std::string& prefix) {
        auto load = parameterLoader(node, prefix);
        load("control_delay_compensation", control_delay_s);
        load("deadzone_speed_threshold", deadzone_speed);
        load("secondary_reference.enable", secondary_reference_enable);
        load("secondary_reference.angle_enable", secondary_reference_angle_enable);
        load("secondary_reference.angle_threshold_deg", secondary_reference_angle_deg);
        load("secondary_reference.min_time_scale", secondary_reference_min_time_scale);
        load("dt", mpc.dt);
        load("lookahead_time", mpc.lookahead_time);
        if (!std::isfinite(mpc.dt) || mpc.dt <= 0.0 || !std::isfinite(mpc.lookahead_time) ||
            mpc.lookahead_time <= 0.0 ||
            mpc.lookahead_time / mpc.dt > std::numeric_limits<int>::max() / 3)
            throw std::invalid_argument(prefix + " invalid prediction interval or horizon");
        mpc.horizon = std::max(1, static_cast<int>(std::ceil(mpc.lookahead_time / mpc.dt)));

        auto bounds = [&](const std::string& key, double& lower, double& upper) {
            load("constraints." + key + ".min", lower);
            load("constraints." + key + ".max", upper);
            if (!std::isfinite(lower) || !std::isfinite(upper) || lower > upper)
                throw std::invalid_argument(prefix + ".constraints." + key + " invalid bounds");
        };
        bounds("velocity.x", mpc.vx_min, mpc.vx_max);
        bounds("velocity.y", mpc.vy_min, mpc.vy_max);
        bounds("velocity.omega", mpc.omega_min, mpc.omega_max);
        load("constraints.acceleration.enable", mpc.use_acc_constraints);
        bounds("acceleration.x", mpc.ax_min, mpc.ax_max);
        bounds("acceleration.y", mpc.ay_min, mpc.ay_max);
        bounds("acceleration.omega", mpc.alpha_min, mpc.alpha_max);
        auto weights = [&](const std::string& key, Eigen::Vector3d& dst) {
            std::vector<double> values{dst.x(), dst.y(), dst.z()};
            load("weights." + key, values);
            if (values.size() != 3 || !std::all_of(values.begin(), values.end(),
                                          [](double v) { return std::isfinite(v) && v >= 0.0; }))
                throw std::invalid_argument(
                    prefix + ".weights." + key + " needs 3 finite non-negative values");
            dst = Eigen::Vector3d(values[0], values[1], values[2]);
        };
        weights("state", mpc.Q);
        weights("command", mpc.R);
        mpc.q_along = mpc.Q.x();
        mpc.q_cross = mpc.Q.y();
        load("weights.along", mpc.q_along);
        load("weights.cross", mpc.q_cross);
        auto& cost = mpc.obstacles;
        cost.enable = true;
        load("obstacle_cost.enable", cost.enable);
        load("obstacle_cost.weight", cost.weight);
        load("obstacle_cost.clearance", cost.clearance);
        load("obstacle_cost.iterations", cost.iterations);
        load("obstacle_cost.trust_radius", cost.trust_radius);
        if (!std::isfinite(cost.weight) || cost.weight < 0.0 || !std::isfinite(cost.clearance) ||
            cost.clearance <= 0.0 || !std::isfinite(cost.trust_radius) ||
            cost.trust_radius <= 0.0 || cost.trust_radius > 1.0 || cost.iterations < 1 ||
            cost.iterations > 5)
            throw std::invalid_argument(prefix + ".obstacle_cost invalid");
        if (!std::isfinite(mpc.q_along) || mpc.q_along <= 0.0 || !std::isfinite(mpc.q_cross) ||
            mpc.q_cross <= 0.0 || !std::isfinite(control_delay_s) || control_delay_s < 0 ||
            !std::isfinite(deadzone_speed) || deadzone_speed < 0 ||
            (secondary_reference_enable &&
                (!std::isfinite(secondary_reference_angle_deg) ||
                    secondary_reference_angle_deg <= 0 || secondary_reference_angle_deg >= 90 ||
                    !std::isfinite(secondary_reference_min_time_scale) ||
                    secondary_reference_min_time_scale <= 0 ||
                    secondary_reference_min_time_scale > 1)))
            throw std::invalid_argument(
                prefix + " invalid weights, delay, deadzone or secondary reference");
    }
};

struct SearchConfig {
    bool use_smac{true}, allow_unknown{false}, use_esdf_cost{true};
    double tolerance{0.5}, goal_approach_max_shorten{1.5};
    double esdf_weight{1.0}, esdf_decay{0.8}, esdf_max_cost{0.5}, minimum_clearance{0.0};
};

struct PlannerConfig {
    SearchConfig search;
    minco_planner::OptimizerConfig optimizer;
    minco_planner::RecoverServer::Config recovery;
    minco_planner::PlannerPerformanceConfig performance;
    ClearanceBrakingParams braking{1.2, 0.20};
    GoalApproachParams goal_approach;
    double boundary_margin{0.2}, boundary_sample_step{0.1};
    double corridor_radius{0.28}, swept_radius{0.302}, extra_margin{0.05};
    bool allow_undersized_clearance{false};
    double collision_dist{0.38}, lookahead_dist{10.0}, goal_tolerance{0.15};
    double replan_period_s{0.2}, replan_continuity_time_s{0.3}, max_yaw_dot{3.14};
    bool use_yaw_opt{true}, clearance_detour_enable{true}, escape_enable{true};
    double escape_min_length{0.08}, escape_buffer{0.05};
    int64_t failure_log_first_n{10}, failure_log_every_n{25}, failure_summary_every{50};

    template <typename NodeT> void loadFromRosNode(const NodeT& node, const std::string& prefix) {
        auto load = parameterLoader(node, prefix);
        tuning_prefix_ = prefix + ".";
        forEachTunable(
            [&](const char* key, auto& value) { load(key, value, ParameterAccess::Tunable); });
        load("use_smac", search.use_smac);
        load("allow_unknown", search.allow_unknown);
        load("tolerance", search.tolerance);
        load("local_window.boundary_margin", boundary_margin);
        load("local_window.boundary_sample_step", boundary_sample_step);
        load("corridor.robot_radius", corridor_radius);
        load("corridor.swept_radius", swept_radius);
        load("corridor.extra_margin", extra_margin);
        load("corridor.allow_undersized_clearance", allow_undersized_clearance);
        load("recovery_server.fail_threshold", recovery.fail_threshold);
        load("recovery_server.cooldown_sec", recovery.cooldown_sec);
        load("recovery_server.recovery_window_sec", recovery.recovery_window_sec);
        load("recovery_server.escape_speed", recovery.escape_speed);
        auto perf = parameterLoader(node, prefix + ".performance");
        perf("enable", performance.enable);
        perf("print_enable", performance.print_enable);
        perf("detailed_csv_enable", performance.detailed_csv_enable);
        perf("odom_sub_debug_enable", performance.odom_sub_debug_enable);
        perf("print_period_sec", performance.print_period_sec);
        perf("csv_flush_every_n", performance.csv_flush_every_n);
        perf("minco_csv_path", performance.detailed_csv_path);
        perf("run_id", performance.run_id);
        perf("scenario", performance.scenario);
        perf("variant", performance.variant);

        auto opt = parameterLoader(node, prefix + ".minco_optimizer");
        opt("lookahead_dist", lookahead_dist);
        opt("traj_goal_tolerance", goal_tolerance);
        opt("goal_approach_max_shorten", search.goal_approach_max_shorten);
        opt("replan_period_s", replan_period_s);
        opt("replan_continuity_time_s", replan_continuity_time_s);
        opt("enable_yaw_opt", use_yaw_opt);
        opt("max_yaw_dot", max_yaw_dot);
        opt("clearance_detour_enable", clearance_detour_enable);
        opt("stuck_escape.enable", escape_enable);
        opt("stuck_escape.min_length", escape_min_length);
        opt("stuck_escape.buffer", escape_buffer);
        opt("failure_log_first_n", failure_log_first_n);
        opt("failure_log_every_n", failure_log_every_n);
        opt("failure_summary_every", failure_summary_every);
        opt("collision_dist", collision_dist);
        opt("clearance_braking.deceleration", braking.deceleration);
        opt("clearance_braking.reaction_time", braking.reaction_time);
        opt("goal_approach.deceleration", goal_approach.deceleration);
        opt("goal_approach.stop_margin", goal_approach.stop_margin);
        opt("goal_approach.min_speed", goal_approach.min_speed);
        opt("goal_approach.reaction_time", goal_approach.reaction_time);
        opt("safe_dist", optimizer.safe_dist);
        opt("turn_angle_deadzone", optimizer.turn_angle_deadzone);
        opt("turn_angle_saturation", optimizer.turn_angle_saturation);
        opt("min_turn_vel", optimizer.min_turn_vel);
        opt("decay_power", optimizer.decay_power);
        opt("smooth_eps", optimizer.smooth_eps);
        opt("integral_res", optimizer.integral_res);
        opt("opt_accuracy", optimizer.opt_accuracy);
        opt("print_optimizer_log", optimizer.print_optimizer_log);
        opt("two_stage_enable", optimizer.two_stage_enable);
        opt("stage1_time_balance_weight", optimizer.stage1_time_balance_weight);
        opt("stage1_time_balance_ratio", optimizer.stage1_time_balance_ratio);
        opt("stage2_directional_gradient_enable", optimizer.stage2_directional_gradient_enable);
        opt("penalty_weight_time", optimizer.rho);
        validate();
        if (allow_undersized_clearance)
            RCLCPP_WARN(node->get_logger(),
                "Clearance override enabled: effective %.3f m, swept radius + margin %.3f m",
                effectiveClearanceThreshold(collision_dist), swept_radius + extra_margin);
    }

    void validate() {
        auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };
        auto nonnegative = [](double v) { return std::isfinite(v) && v >= 0.0; };
        if (!nonnegative(search.tolerance) || !nonnegative(search.goal_approach_max_shorten) ||
            !nonnegative(search.esdf_weight) || !positive(search.esdf_decay) ||
            !nonnegative(search.esdf_max_cost) || !nonnegative(search.minimum_clearance))
            throw std::invalid_argument("Invalid global search tolerance or ESDF cost");
        if (!nonnegative(boundary_margin) || !positive(boundary_sample_step) ||
            !positive(lookahead_dist) || !positive(goal_tolerance) || !positive(replan_period_s) ||
            !nonnegative(replan_continuity_time_s) || !positive(max_yaw_dot) ||
            !positive(escape_min_length) || !nonnegative(escape_buffer))
            throw std::invalid_argument("Invalid local window or replanning parameters");
        if (!nonnegative(collision_dist) || !positive(corridor_radius) || !positive(swept_radius) ||
            !nonnegative(extra_margin) || swept_radius < corridor_radius ||
            (!allow_undersized_clearance &&
                effectiveClearanceThreshold(collision_dist) < swept_radius + extra_margin))
            throw std::invalid_argument(
                "Invalid corridor geometry or insufficient swept clearance");
        if (!std::isfinite(braking.deceleration) || !nonnegative(braking.reaction_time) ||
            !std::isfinite(goal_approach.deceleration) ||
            (goal_approach.deceleration > 0.0 && !goal_approach.valid()))
            throw std::invalid_argument("Invalid braking or goal approach parameters");
        if (recovery.fail_threshold <= 0 || !nonnegative(recovery.cooldown_sec) ||
            !positive(recovery.recovery_window_sec) || !positive(recovery.escape_speed))
            throw std::invalid_argument("Invalid recovery_server parameters");
        if (!positive(optimizer.max_vel) || !positive(optimizer.max_acc) ||
            !nonnegative(optimizer.safe_dist) || !positive(optimizer.smooth_eps) ||
            !positive(optimizer.opt_accuracy) || optimizer.integral_res < 1 ||
            !nonnegative(optimizer.stage1_time_balance_weight) ||
            !nonnegative(optimizer.stage1_time_balance_ratio) || !nonnegative(optimizer.rho) ||
            !nonnegative(optimizer.turn_angle_deadzone) ||
            !positive(optimizer.turn_angle_saturation) ||
            optimizer.turn_angle_saturation <= optimizer.turn_angle_deadzone ||
            !nonnegative(optimizer.min_turn_vel) || !positive(optimizer.decay_power) ||
            optimizer.penaltyWeights.size() != 5 || !optimizer.penaltyWeights.allFinite() ||
            optimizer.penaltyWeights.minCoeff() < 0.0)
            throw std::invalid_argument("Invalid MINCO bounds, weights or sampling parameters");
        optimizer.magnitudeBounds =
            Eigen::Vector3d(optimizer.safe_dist, optimizer.max_vel, optimizer.max_acc);
    }

    // 调参先校验整批候选值，再在两次规划之间生效。结构和安全参数仅在启动时读取。
    bool applyTuning(const std::vector<rclcpp::Parameter>& parameters) {
        auto next = *this;
        bool changed = false;
        for (const auto& parameter : parameters) {
            const auto& name = parameter.get_name();
            if (name.rfind(tuning_prefix_, 0) != 0)
                continue;
            const auto key = name.substr(tuning_prefix_.size());
            bool matched = false;
            next.forEachTunable([&](const char* field, auto& value) {
                if (key != field)
                    return;
                using Value = std::decay_t<decltype(value)>;
                if constexpr (std::is_same_v<Value, bool>)
                    value = parameter.as_bool();
                else
                    value = parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
                                ? static_cast<double>(parameter.as_int())
                                : parameter.as_double();
                matched = true;
            });
            if (!matched)
                throw std::invalid_argument(name + " requires restart");
            changed = true;
        }
        if (!changed)
            return false;
        next.validate();
        *this = std::move(next);
        return true;
    }

private:
    // 声明参数和热更新共用这一份绑定，只有这里列出的值在运行时可写。
    template <typename Visitor> void forEachTunable(Visitor visit) {
        visit("smac_2d.use_esdf_cost", search.use_esdf_cost);
        visit("smac_2d.esdf_weight", search.esdf_weight);
        visit("smac_2d.esdf_decay", search.esdf_decay);
        visit("smac_2d.esdf_max_cost", search.esdf_max_cost);
        visit("smac_2d.minimum_clearance", search.minimum_clearance);
        visit("minco_optimizer.max_velocity", optimizer.max_vel);
        visit("minco_optimizer.max_acceleration", optimizer.max_acc);
        visit("minco_optimizer.penalty_weight_pos", optimizer.penaltyWeights(0));
        visit("minco_optimizer.penalty_weight_vel", optimizer.penaltyWeights(1));
        visit("minco_optimizer.penalty_weight_acc", optimizer.penaltyWeights(2));
        visit("minco_optimizer.penalty_weight_att", optimizer.penaltyWeights(3));
        visit("minco_optimizer.penalty_weight_time_barrier", optimizer.penaltyWeights(4));
    }
    std::string tuning_prefix_{"planner."};
};

// 由已加载的配置生成各组件的运行参数。
struct TaskManagerParams {
    std::string frame;
    double odom_timeout_s, map_timeout_s, trajectory_timeout_s;
    double goal_tolerance, replan_period_s;
    minco_planner::RecoverServer::Config recovery;

    TaskManagerParams(const NodeConfig& node = {}, const PlannerConfig& planner = {})
        : frame(node.odom_frame), odom_timeout_s(node.odom_timeout_s),
          map_timeout_s(node.local_map_timeout_s), trajectory_timeout_s(node.trajectory_timeout_s),
          goal_tolerance(planner.goal_tolerance), replan_period_s(planner.replan_period_s),
          recovery(planner.recovery) {}
};

struct PathExecutorParams {
    double max_speed{3.0};
    double max_acceleration{4.0};
    double trajectory_timeout_s{};
    double odom_timeout_s{};
    double control_delay_s{};
    double deadzone_speed{};
    std::string odom_frame;
    double collision_clearance{};
    /// Additional clearance for stopping when moving toward an obstacle.
    ClearanceBrakingParams clearance_braking{};
    /// Resample the MPC reference after a first solve when the predicted world
    /// velocity diverges from the route tangent.
    bool secondary_reference_enable{false};
    bool secondary_reference_angle_enable{true};
    double secondary_reference_angle_deg{20.0};
    /// Hard lower bound on every resampled time scale.
    double secondary_reference_min_time_scale{0.35};
    /// 局部图最后一次有效观测允许的最大年龄（秒）。
    double local_map_timeout_s{};
    /// 目标接近减速带：用实测刹车能力给"沿已提交轨迹的剩余弧长 → 允许速度"
    /// 封顶。规划侧 seed 也做同一件事；这里兜住"规划来不及、轨迹已过期但仍在
    /// 缓冲窗口内"的情况。`deceleration <= 0` 表示关闭。
    GoalApproachParams goal_approach{};
};

inline PathExecutorParams executionParams(
    const NodeConfig& node, const PlannerConfig& planner, const TrackingConfig& tracking) {
    PathExecutorParams params;
    params.max_speed = node.max_speed;
    params.max_acceleration = node.max_acceleration;
    params.odom_frame = node.odom_frame;
    params.trajectory_timeout_s = node.trajectory_timeout_s;
    params.odom_timeout_s = node.odom_timeout_s;
    params.local_map_timeout_s = node.local_map_timeout_s;
    params.collision_clearance = planner.collision_dist;
    params.clearance_braking = planner.braking;
    params.goal_approach = planner.goal_approach;
    params.control_delay_s = tracking.control_delay_s;
    params.deadzone_speed = tracking.deadzone_speed;
    params.secondary_reference_enable = tracking.secondary_reference_enable;
    params.secondary_reference_angle_enable = tracking.secondary_reference_angle_enable;
    params.secondary_reference_angle_deg = tracking.secondary_reference_angle_deg;
    params.secondary_reference_min_time_scale = tracking.secondary_reference_min_time_scale;
    return params;
}

} // namespace mas2027_nav_executor
