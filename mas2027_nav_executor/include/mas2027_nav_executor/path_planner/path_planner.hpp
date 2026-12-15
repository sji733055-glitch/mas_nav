#pragma once

#include "mas2027_nav_executor/config.hpp"
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "mas2027_nav_executor/path_planner/planning_result.hpp"
#include "rclcpp/node.hpp"

namespace minco_planner {
class MincoPlanner;
class GlobalPathSearcher;
}

namespace mas2027_nav_executor {

// 独立规划 worker：请求与结果各保留一个槽位；新请求覆盖旧请求，旧计算结果不能回流。
class PathPlanner final {
public:
    using PlanFunction = std::function<PlanningResult(const PlanningRequest&)>;
    PathPlanner(const rclcpp::Node::SharedPtr& node, const NodeConfig& config,
        const PlannerConfig& planner);
    // 可注入计算实现，用于独立验证调度与取消契约。
    explicit PathPlanner(PlanFunction compute);
    ~PathPlanner();
    PathPlanner(const PathPlanner&) = delete;
    PathPlanner& operator=(const PathPlanner&) = delete;

    bool submit(PlanningRequest request);
    std::optional<PlanningResult> tryTakeResult();
    void cancel();
    void stop();
    bool busy() const;

private:
    void workerLoop();
    PlanningResult compute(const PlanningRequest& request, uint64_t revision);
    bool cancelled(uint64_t revision) const;
    rcl_interfaces::msg::SetParametersResult tune(const std::vector<rclcpp::Parameter>& parameters);

    std::unique_ptr<minco_planner::GlobalPathSearcher> search_;
    std::unique_ptr<minco_planner::MincoPlanner> local_;
    PlannerConfig config_;
    bool tuning_pending_{false};
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr tuning_callback_;
    PlanFunction compute_;
    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::optional<PlanningRequest> pending_;
    std::optional<PlanningResult> result_;
    uint64_t revision_{0};
    bool running_{false};
    bool stopping_{false};
    std::thread worker_;
};

} // namespace mas2027_nav_executor
