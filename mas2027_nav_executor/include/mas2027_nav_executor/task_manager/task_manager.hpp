#pragma once

#include <optional>
#include <string>
#include "mas2027_nav_executor/config.hpp"
#include "mas2027_nav_executor/path_executor/state/execution_state.hpp"
#include "mas2027_nav_executor/path_planner/path_planner.hpp"
#include "mas2027_nav_executor/task_manager/recovery/recovery_behaivor.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/time.hpp"

namespace mas2027_nav_executor {

// 主节点串行调用。只管理任务、请求派发和结果接纳；从不等待 worker，也不操作 MINCO。
class TaskManager final {
public:
    enum class State { IDLE, PLANNING, FOLLOWING, RECOVERING, GOAL_INVALID };
    TaskManager(PathPlanner& planner, TaskManagerParams params, rclcpp::Logger logger);
    // 空字符串表示接纳新目标的输入条件已经满足。查询本身不改变任务。
    std::string goalInputError(const NavigationSnapshot& input, const rclcpp::Time& now) const;
    bool acceptGoal(const geometry_msgs::msg::PoseStamped& goal, const NavigationSnapshot& input,
        const rclcpp::Time& now);
    void reportExecution(const TrajectoryPlan::ConstPtr& plan, ExecutorStatus status);
    void tick(const NavigationSnapshot& input, std::optional<PlanningResult> result,
        const rclcpp::Time& now);
    TrajectoryPlan::ConstPtr trackingPlan() const {
        return tracking_plan_;
    }
    TrajectoryPlan::ConstPtr activePlan() const;
    bool acceptsPlan(const TrajectoryPlan::ConstPtr& plan) const;
    bool hasActiveGoal() const {
        return goal_.has_value() && state_ != State::GOAL_INVALID;
    }
    uint64_t goalId() const {
        return goal_id_;
    }
    uint64_t generation() const {
        return generation_;
    }
    State state() const {
        return state_;
    }

private:
    std::string inputError(const NavigationSnapshot& input, double now_s) const;
    bool trajectoryValid(double now_s) const;
    void invalidate();
    bool dispatch(PlanningAction action, const NavigationSnapshot& input, double now_s);
    void consume(PlanningResult result, const NavigationSnapshot& input, double now_s);
    void handleFailure(const NavigationSnapshot& input, double now_s);

    PathPlanner& planner_;
    TaskManagerParams params_;
    rclcpp::Logger logger_;
    minco_planner::RecoverServer recovery_;
    std::optional<geometry_msgs::msg::PoseStamped> goal_;
    TrajectoryPlan::ConstPtr tracking_plan_;
    uint64_t map_source_id_{0};
    uint64_t goal_id_{0};
    uint64_t generation_{0};
    uint64_t request_id_{0};
    std::optional<uint64_t> inflight_;
    State state_{State::IDLE};
    bool input_ready_{false};
    unsigned execution_failures_{0};
    bool blocked_{false};
    Eigen::Vector2d escape_velocity_{Eigen::Vector2d::Zero()};
    double now_s_{0.0};
    double last_plan_attempt_s_{-1.0};
    double last_local_replan_s_{-1.0};
};

} // namespace mas2027_nav_executor
