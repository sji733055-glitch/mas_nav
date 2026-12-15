#ifndef MINCO_PLANNER__GLOBAL_PATH_SEARCHER_HPP_
#define MINCO_PLANNER__GLOBAL_PATH_SEARCHER_HPP_

#include <memory>
#include <functional>
#include "mas2027_nav_executor/path_planner/planning_input.hpp"
#include "mas2027_nav_executor/path_planner/search/astar.hpp"
#include "mas2027_nav_executor/path_planner/search/smac/smac_planner_2d_simple.hpp"
#include "rclcpp/logger.hpp"

namespace mas2027_nav_executor {
struct SearchConfig;
}

namespace minco_planner {

// 全局搜索仅访问 map 坐标系下的先验图，由规划线程独占。
class GlobalPathSearcher {
public:
    void configure(const mas2027_nav_executor::SearchConfig& config, rclcpp::Logger logger);
    void updateCosts(const mas2027_nav_executor::SearchConfig& config);
    bool plan(const mas2027_nav_executor::PlanningRequest& request,
        mas2027_nav_executor::GlobalPath& path, std::function<bool()> cancelled);

    /// 最近一次 plan() 是否确认“任务目标在已知障碍内且附近没有安全排出点”。
    /// 调用方据此停止旧轨迹，不能把它当成普通的临时搜索失败继续跟随。
    bool lastGoalInvalid() const {
        return last_goal_invalid_;
    }
    bool lastGoalBlockedRetryable() const {
        return last_goal_blocked_retryable_;
    }

    /// 最近一次成功路径是否把原始目标替换成接近点/排出点。若是，任务层应把
    /// 该路径终点视为本目标的合法终止点，而不是继续追逐障碍内的原始坐标。
    bool lastGoalShifted() const {
        return last_goal_shifted_;
    }

private:
    std::unique_ptr<Astar> astar_;
    std::unique_ptr<mas2027_nav_executor::smac::SmacPlanner2DSimple> smac_;
    bool use_smac_{false};
    bool allow_unknown_{true};
    double tolerance_{0.5};
    double goal_approach_max_shorten_{1.5};
    bool last_goal_invalid_{false};
    bool last_goal_blocked_retryable_{false};
    bool last_goal_shifted_{false};
    rclcpp::Logger logger_{rclcpp::get_logger("GlobalPathSearcher")};
};

} // namespace minco_planner

#endif // MINCO_PLANNER__GLOBAL_PATH_SEARCHER_HPP_
