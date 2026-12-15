#include "mas2027_nav_executor/nav_executor_node.hpp"

#include <chrono>
#include <cmath>
#include <utility>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mas2027_nav_executor {

NavExecutorNode::NavExecutorNode()
    : Node("nav_executor"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    config_.loadFromRosNode(this, "node");
    tracking_config_.loadFromRosNode(this, "mpc");
    setupNavigation();
    setupInterfaces();
}

void NavExecutorNode::setupNavigation() {
    // 同时支持通配 YAML 和只指定 nav_executor 的参数文件，规划参数只声明一次。
    rclcpp::NodeOptions options;
    for (const auto& [key, value] : get_node_parameters_interface()->get_parameter_overrides()) {
        if (key.rfind("planner.", 0) == 0 || key == "use_sim_time")
            options.append_parameter_override(key, value);
    }
    planning_node_ = std::make_shared<rclcpp::Node>("nav_executor_planner", options);
    planner_config_.loadFromRosNode(planning_node_, "planner");
    maps_ = std::make_unique<MapManager>(config_.map_frame, config_.odom_frame);
    planner_ = std::make_unique<PathPlanner>(planning_node_, config_, planner_config_);
    tasks_ = std::make_unique<TaskManager>(
        *planner_, TaskManagerParams{config_, planner_config_}, get_logger());
    tracker_ = std::make_unique<PathExecutor>(
        tracking_config_.mpc, executionParams(config_, planner_config_, tracking_config_));
}

void NavExecutorNode::setupInterfaces() {
    map_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = map_group_;
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    global_sub_ = create_subscription<nav_grid::GridMap>(
        config_.global_map_sub, qos,
        [this](nav_grid::GridMap::ConstSharedPtr grid) { receiveMap(std::move(grid), false); },
        options);
    local_sub_ = create_subscription<nav_grid::GridMap>(
        config_.local_map_sub, qos,
        [this](nav_grid::GridMap::ConstSharedPtr grid) { receiveMap(std::move(grid), true); },
        options);
    // TF 可能晚于首帧地图到达，重试时绝不改写局部图的观测时间。
    transform_timer_ = create_wall_timer(
        std::chrono::milliseconds(100), [this] { updateAlignment(); }, map_group_);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(config_.odom_sub,
        rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr odom) {
            if (odom->header.frame_id != config_.odom_frame) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Expected odometry in %s, received %s", config_.odom_frame.c_str(),
                    odom->header.frame_id.c_str());
                odom_.reset();
                return;
            }
            odom_ = std::move(odom);
        });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(config_.goal_sub,
        rclcpp::QoS(1), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr goal) {
            receiveGoal(std::move(goal));
        });
    using CheckReady = std_srvs::srv::Trigger;
    ready_service_ = create_service<CheckReady>("~/check_ready",
        [this](CheckReady::Request::SharedPtr, CheckReady::Response::SharedPtr reply) {
            const auto snapshot = maps_->snapshot(odom_);
            const auto error = tasks_->goalInputError(snapshot, now());
            reply->success = error.empty();
            reply->message = reply->success ? "ready" : error;
        });
    trajectory_pub_ =
        create_publisher<interfaces::msg::MpcPositionCommand>(config_.trajectory_pub, 1);
    command_pub_ = create_publisher<geometry_msgs::msg::Twist>(config_.cmd_vel_pub, 1);
    chassis_command_pub_ =
        create_publisher<interfaces::msg::ChassisCommand>(config_.chassis_cmd_pub, 1);
    control_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / config_.control_rate_hz), [this] { controlTick(); });
}

void NavExecutorNode::receiveMap(nav_grid::GridMap::ConstSharedPtr map, bool local) {
    try {
        const bool changed =
            local ? maps_->updateLocal(std::move(map)) : maps_->updateGlobal(std::move(map));
        if (changed)
            updateAlignment();
    } catch (const std::invalid_argument& error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Rejected %s GridMap: %s",
            local ? "local" : "global", error.what());
    }
}

void NavExecutorNode::updateAlignment() {
    try {
        maps_->align(
            tf_buffer_.lookupTransform(config_.map_frame, config_.odom_frame, tf2::TimePointZero));
    } catch (const tf2::TransformException& error) {
        maps_->align(std::nullopt);
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 3000, "Waiting for map alignment: %s", error.what());
    }
}

void NavExecutorNode::receiveGoal(geometry_msgs::msg::PoseStamped::ConstSharedPtr goal) {
    const auto snapshot = maps_->snapshot(odom_);
    auto mapped = *goal;
    mapped.header.stamp = builtin_interfaces::msg::Time{};
    if (mapped.header.frame_id.empty())
        mapped.header.frame_id = config_.odom_frame;
    try {
        if (mapped.header.frame_id == config_.odom_frame) {
            const auto odom_goal = mapped;
            tf2::doTransform(odom_goal, mapped, snapshot.priorTransform());
        } else if (mapped.header.frame_id != config_.map_frame) {
            mapped = tf_buffer_.transform(mapped, config_.map_frame);
        }
    } catch (const tf2::TransformException& error) {
        RCLCPP_WARN(get_logger(), "Could not transform navigation goal: %s", error.what());
        return;
    }
    tasks_->acceptGoal(mapped, snapshot, now());
}

void NavExecutorNode::controlTick() {
    const auto snapshot = maps_->snapshot(odom_);
    auto result = planner_->tryTakeResult();
    ExecutorInput input;
    input.stamp = now();
    tasks_->tick(snapshot, std::move(result), input.stamp);
    input.odom = snapshot.odometry;
    input.plan = tasks_->trackingPlan();
    input.allow_motion = tasks_->acceptsPlan(input.plan);
    input.environment = ExecutionEnvironment::fromSnapshot(snapshot);
    if (input.allow_motion && input.plan->request_id != last_published_request_) {
        trajectory_pub_->publish(*input.plan->trajectory);
        last_published_request_ = input.plan->request_id;
    }
    const auto output = tracker_->computeCommand(input);
    tasks_->reportExecution(input.plan, output.status);
    publishCommand(output, input.stamp);
}

void NavExecutorNode::publishCommand(const ExecutorOutput& output, const rclcpp::Time& stamp) {
    if (output.soft_obstacle_iterations > 0) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "MPC obstacle cost: iterations=%d cost=%.3f minimum_distance=%.3f m",
            output.soft_obstacle_iterations, output.soft_obstacle_cost,
            output.soft_obstacle_min_distance);
    }
    if (output.secondary_reference_applied) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "Secondary MPC reference: max_angle=%.1f deg "
            "min_scale=%.2f solve=%s %.2f ms",
            output.secondary_reference_max_angle_deg, output.secondary_reference_min_time_scale,
            output.secondary_reference_solve_ok ? "ok" : "fallback",
            output.secondary_reference_solve_ms);
    }
    if (output.goal_approach_capped) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "Goal-approach speed cap: remaining=%.2f m "
            "allowed=%.2f m/s (decel=%.2f m/s^2)",
            output.goal_approach_remaining_m, output.goal_approach_allowed_speed,
            planner_config_.goal_approach.deceleration);
    }
    if (output.clearance_braking_capped) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "Clearance braking cap: ESDF=%.2f m allowed=%.2f m/s",
            output.clearance_braking_distance_m, output.clearance_braking_allowed_speed);
    }
    command_pub_->publish(output.command);
    interfaces::msg::ChassisCommand chassis_command;
    chassis_command.header.stamp = stamp;
    chassis_command.header.frame_id = kCommandFrame;
    chassis_command.vx = static_cast<float>(output.command.linear.x);
    chassis_command.vy = static_cast<float>(output.command.linear.y);
    chassis_command.mode = static_cast<uint8_t>(config_.chassis_mode);
    chassis_command.small_yaw_ref = 0.0F;
    chassis_command.follow_gimbal = false;
    chassis_command_pub_->publish(chassis_command);
    const auto& safety = tracker_->lastSafetyDetail();
    TrackingMonitor::logStatus({output.status, safety.reason, safety.value, safety.threshold},
        get_logger(), *get_clock(), config_.odom_frame);
}
} // namespace mas2027_nav_executor
