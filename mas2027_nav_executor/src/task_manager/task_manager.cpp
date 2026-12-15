#include "mas2027_nav_executor/task_manager/task_manager.hpp"

#include <cmath>
#include <utility>
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mas2027_nav_executor {

TaskManager::TaskManager(PathPlanner& planner, TaskManagerParams params, rclcpp::Logger logger)
    : planner_(planner), params_(std::move(params)), logger_(std::move(logger)) {
    recovery_.configure(params_.recovery);
}

std::string TaskManager::inputError(const NavigationSnapshot& input, double now_s) const {
    if (!input.odometry)
        return "odom_unavailable";
    if (!input.prior_query)
        return "global_map_unavailable";
    if (!input.local_map)
        return "local_map_unavailable";
    if (input.frame != params_.frame || input.odometry->header.frame_id != input.frame)
        return "odom_frame_mismatch";
    if (input.odometry->child_frame_id != kCommandFrame)
        return "odom_child_frame_mismatch";
    if (!input.planning_to_prior || !input.prior_to_planning)
        return "tf_unavailable";
    if (!input.maps.planner.hard_cost || !input.maps.follower.soft_current_cost ||
        !input.maps.follower.hard_route_cost)
        return "map_alignment_unavailable";
    const double map_age = std::abs(now_s - input.local_map->snapshotStampSeconds());
    if (!std::isfinite(map_age) || map_age > params_.map_timeout_s)
        return "local_map_stale";
    const auto& stamp = input.odometry->header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000)
        return "odom_stamp_invalid";
    const double odom_age = std::abs(now_s - rclcpp::Time(stamp).seconds());
    if (!std::isfinite(odom_age) || odom_age > params_.odom_timeout_s)
        return "odom_stale";
    const auto& twist = input.odometry->twist.twist;
    const auto& p = input.odometry->pose.pose.position;
    const auto& q = input.odometry->pose.pose.orientation;
    const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(norm) ||
        norm <= 1e-12 || !std::isfinite(twist.linear.x) || !std::isfinite(twist.linear.y) ||
        !std::isfinite(twist.angular.z))
        return "odom_invalid";
    return {};
}

std::string TaskManager::goalInputError(
    const NavigationSnapshot& input, const rclcpp::Time& now) const {
    if (auto error = inputError(input, now.seconds()); !error.empty())
        return error;
    const auto& p = input.odometry->pose.pose.position;
    unsigned x, y;
    if (!input.local_map->worldToMap(p.x, p.y, x, y))
        return "start_outside_local_map";
    if (!input.local_map->isFree(x, y))
        return "start_occupied_or_unknown";
    if (!input.local_map->query({p.x, p.y, 0.0}).ok)
        return "local_esdf_invalid";
    return {};
}

bool TaskManager::acceptGoal(const geometry_msgs::msg::PoseStamped& goal,
    const NavigationSnapshot& input, const rclcpp::Time& now) {
    const auto reject = [&](const char* reason) {
        RCLCPP_WARN(logger_, "Goal rejected: %s", reason);
        return false;
    };
    if (auto error = goalInputError(input, now); !error.empty())
        return reject(error.c_str());
    const auto& target = goal.pose.position;
    const auto& orientation = goal.pose.orientation;
    const double norm = orientation.x * orientation.x + orientation.y * orientation.y +
                        orientation.z * orientation.z + orientation.w * orientation.w;
    if (goal.header.frame_id != input.global_frame || !std::isfinite(target.x) ||
        !std::isfinite(target.y) || !std::isfinite(target.z) || !std::isfinite(norm) ||
        norm <= 1e-12)
        return reject("invalid_goal_pose_or_frame");
    unsigned x, y;
    if (!input.prior_query->worldToMap(target.x, target.y, x, y))
        return reject("goal_outside_global_map");
    if (!input.prior_query->isFree(x, y))
        return reject("goal_occupied_or_unknown");
    // 重复发布同一目标不打断正在计算的请求。实际目标变化必须换代。
    if (hasActiveGoal() && map_source_id_ == input.map_source_id && goal_->pose == goal.pose)
        return true;
    map_source_id_ = input.map_source_id;
    goal_ = goal;
    recovery_.setMissionGoal(*goal_);
    ++goal_id_;
    invalidate();
    state_ = State::PLANNING;
    last_plan_attempt_s_ = -1.0;
    RCLCPP_INFO(logger_, "Queued goal %llu generation %llu (%.2f, %.2f)",
        static_cast<unsigned long long>(goal_id_), static_cast<unsigned long long>(generation_),
        target.x, target.y);
    return true;
}

void TaskManager::invalidate() {
    ++generation_;
    planner_.cancel();
    inflight_.reset();
    tracking_plan_.reset();
    execution_failures_ = 0;
    blocked_ = false;
}

TrajectoryPlan::ConstPtr TaskManager::activePlan() const {
    return tracking_plan_ && tracking_plan_->goal_id == goal_id_ &&
                   tracking_plan_->generation == generation_
               ? tracking_plan_
               : nullptr;
}

bool TaskManager::trajectoryValid(double now_s) const {
    const auto active = activePlan();
    return active && active->usableAt(now_s, params_.trajectory_timeout_s);
}

bool TaskManager::acceptsPlan(const TrajectoryPlan::ConstPtr& plan) const {
    return input_ready_ && hasActiveGoal() && plan && plan == tracking_plan_ &&
           plan->map_source_id == map_source_id_ &&
           (state_ == State::FOLLOWING || state_ == State::RECOVERING) && trajectoryValid(now_s_);
}

bool TaskManager::dispatch(PlanningAction action, const NavigationSnapshot& input, double now_s) {
    if (!goal_ || inflight_)
        return false;
    PlanningRequest request;
    request.input = input;
    if (action == PlanningAction::LOCAL_ONLY) {
        if (trajectoryValid(now_s))
            request.previous = activePlan();
        else
            action = PlanningAction::GLOBAL_AND_LOCAL;
    }
    request.goal = *goal_;
    request.goal_id = goal_id_;
    request.generation = generation_;
    request.request_id = ++request_id_;
    request.action = action;
    request.escape_velocity = escape_velocity_;
    if (!planner_.submit(std::move(request)))
        return false;
    inflight_ = request_id_;
    if (action == PlanningAction::GLOBAL_AND_LOCAL || action == PlanningAction::LOCAL_ONLY)
        last_local_replan_s_ = now_s;
    if (state_ == State::PLANNING)
        last_plan_attempt_s_ = now_s;
    return true;
}

void TaskManager::reportExecution(const TrajectoryPlan::ConstPtr& plan, ExecutorStatus status) {
    if (!plan || plan != tracking_plan_ || state_ != State::FOLLOWING)
        return;
    if (status == ExecutorStatus::PUBLISHED) {
        recovery_.onReplanSuccess();
        execution_failures_ = 0;
        blocked_ = false;
    } else if (status == ExecutorStatus::DYNAMIC_BLOCKED ||
               status == ExecutorStatus::SOLVER_FAILED ||
               status == ExecutorStatus::REFERENCE_FAILED) {
        blocked_ = status == ExecutorStatus::DYNAMIC_BLOCKED;
        ++execution_failures_;
    } else {
        execution_failures_ = 0;
    }
}

void TaskManager::handleFailure(const NavigationSnapshot& input, double now_s) {
    const auto query = input.maps.follower.soft_current_cost;
    if (!query || !input.odometry)
        return;
    geometry_msgs::msg::PoseStamped pose;
    pose.header = input.odometry->header;
    pose.pose = input.odometry->pose.pose;
    const auto distance = [query](const Eigen::Vector3d& p) {
        const auto result = query->query(p);
        return result.ok && std::isfinite(result.distance) ? result.distance : 0.0;
    };
    if (distance({pose.pose.position.x, pose.pose.position.y, 0.0}) >= 0.25)
        return;
    const auto decision = recovery_.handleReplanFailure(now_s, pose, distance, escape_velocity_);
    if (decision == minco_planner::RecoverServer::RecoveryDecision::ENTER_EMER_STOP) {
        recovery_.finishRecovery(false, now_s);
        return;
    }
    if (decision == minco_planner::RecoverServer::RecoveryDecision::DO_ESCAPE) {
        invalidate();
        state_ = State::RECOVERING;
        dispatch(PlanningAction::ESCAPE, input, now_s);
        RCLCPP_WARN(logger_, "Robot too close to obstacle; attempting bounded escape");
    }
}

void TaskManager::consume(PlanningResult result, const NavigationSnapshot& input, double now_s) {
    if (!inflight_ || result.request_id != *inflight_ || result.goal_id != goal_id_ ||
        result.generation != generation_)
        return;
    inflight_.reset();
    if (!input_ready_ || result.map_source_id != input.map_source_id)
        return;
    if (!std::isfinite(result.input_stamp_s) || !std::isfinite(result.map_stamp_s) ||
        std::abs(now_s - result.input_stamp_s) > params_.odom_timeout_s ||
        std::abs(now_s - result.map_stamp_s) > params_.map_timeout_s) {
        RCLCPP_WARN(logger_, "Discarding stale planning result for goal %llu request %llu",
            static_cast<unsigned long long>(result.goal_id),
            static_cast<unsigned long long>(result.request_id));
        if (state_ == State::RECOVERING)
            return;
        if (!(state_ == State::FOLLOWING && trajectoryValid(now_s))) {
            invalidate();
            state_ = State::PLANNING;
            last_plan_attempt_s_ = now_s;
        }
        return;
    }
    if (result.code == PlanningResult::Code::SUCCESS && result.plan &&
        result.plan->map_source_id == input.map_source_id && result.plan->goal_id == goal_id_ &&
        result.plan->generation == generation_ && result.plan->request_id == result.request_id &&
        result.plan->usableAt(now_s, params_.trajectory_timeout_s) &&
        result.plan->trajectory->header.frame_id == input.frame &&
        (result.action == PlanningAction::ESCAPE ||
            (result.plan->global_path && result.plan->global_path->size() >= 2 &&
                result.plan->terminal_goal.header.frame_id == input.global_frame))) {
        tracking_plan_ = std::move(result.plan);
        if (result.action != PlanningAction::ESCAPE) {
            state_ = State::FOLLOWING;
            last_local_replan_s_ = now_s;
        }
        return;
    }
    if (result.code == PlanningResult::Code::GOAL_INVALID) {
        invalidate();
        state_ = State::GOAL_INVALID;
        recovery_.clearMissionGoal();
        RCLCPP_ERROR(
            logger_, "Goal confirmed occupied without safe ejection; waiting for a new goal");
        return;
    }
    if (result.code == PlanningResult::Code::GOAL_BLOCKED_RETRYABLE) {
        state_ = State::PLANNING;
        invalidate();
        last_plan_attempt_s_ = now_s;
        return;
    }
    if (state_ == State::RECOVERING && result.action == PlanningAction::ESCAPE)
        return; // 重试或退出恢复统一由 tick() 的恢复窗口判断，避免留下 active 的恢复状态。
    if (state_ == State::FOLLOWING && trajectoryValid(now_s))
        return;
    RCLCPP_WARN(logger_, "Planning failed for goal %llu request %llu: %s",
        static_cast<unsigned long long>(result.goal_id),
        static_cast<unsigned long long>(result.request_id),
        result.failure_reason.empty() ? "incomplete or expired trajectory result"
                                      : result.failure_reason.c_str());
    invalidate();
    state_ = State::PLANNING;
    last_plan_attempt_s_ = now_s;
    handleFailure(input, now_s);
}

void TaskManager::tick(const NavigationSnapshot& input, std::optional<PlanningResult> result,
    const rclcpp::Time& now) {
    now_s_ = now.seconds();
    const auto error = inputError(input, now_s_);
    const bool ready = error.empty();
    // 输入断流和地图换源都撤销当前版本，恢复时从新快照重新规划。
    if (map_source_id_ != input.map_source_id || (input_ready_ && !ready)) {
        map_source_id_ = input.map_source_id;
        invalidate();
        if (hasActiveGoal()) {
            recovery_.setMissionGoal(*goal_);
            state_ = State::PLANNING;
            last_plan_attempt_s_ = last_local_replan_s_ = -1.0;
            RCLCPP_WARN(
                logger_, "Trajectory revoked: %s", ready ? "map_source_changed" : error.c_str());
        }
    }
    input_ready_ = ready;
    if (result)
        consume(std::move(*result), input, now_s_);
    if (!hasActiveGoal() || !input_ready_)
        return;
    const auto& pose = input.odometry->pose.pose;
    const auto plan = activePlan();
    const auto& target = plan && plan->goal_shifted ? plan->terminal_goal : *goal_;
    geometry_msgs::msg::PoseStamped terminal;
    tf2::doTransform(target, terminal, input.planningTransform());
    const double goal_distance = std::hypot(
        pose.position.x - terminal.pose.position.x, pose.position.y - terminal.pose.position.y);
    const auto& velocity = input.odometry->twist.twist.linear;
    if (goal_distance <= params_.goal_tolerance && std::hypot(velocity.x, velocity.y) < 0.3) {
        goal_.reset();
        invalidate();
        state_ = State::IDLE;
        recovery_.clearMissionGoal();
        RCLCPP_INFO(logger_, "Navigation goal reached");
        return;
    }
    if (state_ == State::RECOVERING) {
        const auto query = input.maps.follower.soft_current_cost;
        const auto distance =
            query ? query->query({pose.position.x, pose.position.y, 0.0}) : nav_grid::QueryResult{};
        const bool escaped = distance.ok && distance.distance > 0.40;
        if (escaped || !recovery_.inRecovery(now_s_)) {
            recovery_.finishRecovery(escaped, now_s_);
            invalidate();
            state_ = State::PLANNING;
            last_plan_attempt_s_ = -1.0;
        } else {
            if (!trajectoryValid(now_s_))
                dispatch(PlanningAction::ESCAPE, input, now_s_);
            return;
        }
    }
    if (state_ == State::FOLLOWING &&
        execution_failures_ >= static_cast<unsigned>(params_.recovery.fail_threshold)) {
        const bool obstacle = blocked_;
        invalidate();
        state_ = State::PLANNING;
        last_plan_attempt_s_ = -1.0;
        if (obstacle)
            handleFailure(input, now_s_);
        RCLCPP_WARN(logger_, "Repeated tracking failures. Revoking trajectory and replanning.");
    }
    if (inflight_)
        return;
    if (state_ == State::FOLLOWING) {
        if (!trajectoryValid(now_s_) || last_local_replan_s_ < 0.0 ||
            now_s_ - last_local_replan_s_ >= params_.replan_period_s)
            dispatch(PlanningAction::LOCAL_ONLY, input, now_s_);
    } else if (state_ == State::PLANNING &&
               (last_plan_attempt_s_ < 0.0 || now_s_ - last_plan_attempt_s_ >= 0.5)) {
        dispatch(PlanningAction::GLOBAL_AND_LOCAL, input, now_s_);
    }
}

} // namespace mas2027_nav_executor
