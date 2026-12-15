#include "mas2027_nav_executor/path_planner/path_planner.hpp"

#include <stdexcept>
#include <chrono>
#include "mas2027_nav_executor/path_planner/search/global_path_searcher.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <utility>

#include "mas2027_nav_executor/path_planner/trajectory/minco_planner.hpp"

namespace mas2027_nav_executor {

PathPlanner::PathPlanner(
    const rclcpp::Node::SharedPtr& node, const NodeConfig& config, const PlannerConfig& planner)
    : search_(std::make_unique<minco_planner::GlobalPathSearcher>()),
      local_(std::make_unique<minco_planner::MincoPlanner>(node, config, planner)),
      config_(planner) {
    search_->configure(config_.search, node->get_logger());
    tuning_callback_ = node->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params) { return tune(params); });
    worker_ = std::thread([this] { workerLoop(); });
}

rcl_interfaces::msg::SetParametersResult PathPlanner::tune(
    const std::vector<rclcpp::Parameter>& parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    try {
        std::lock_guard<std::mutex> lock(mutex_);
        if (config_.applyTuning(parameters))
            tuning_pending_ = true;
        result.successful = true;
    } catch (const std::exception& error) {
        result.successful = false;
        result.reason = error.what();
    }
    return result;
}

PathPlanner::PathPlanner(PlanFunction compute) : compute_(std::move(compute)) {
    if (!compute_)
        throw std::invalid_argument("planning worker requires a compute function");
    worker_ = std::thread([this] { workerLoop(); });
}

PathPlanner::~PathPlanner() {
    tuning_callback_.reset();
    stop();
}

bool PathPlanner::submit(PlanningRequest request) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_)
            return false;
        ++revision_;
        result_.reset();
        pending_ = std::move(request);
    }
    condition_.notify_one();
    return true;
}

void PathPlanner::cancel() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++revision_;
    pending_.reset();
    result_.reset();
}

void PathPlanner::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
        ++revision_;
        pending_.reset();
        result_.reset();
    }
    condition_.notify_one();
    if (worker_.joinable())
        worker_.join();
}

bool PathPlanner::busy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return running_ || pending_.has_value();
}

std::optional<PlanningResult> PathPlanner::tryTakeResult() {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(result_, std::nullopt);
}

void PathPlanner::workerLoop() {
    while (true) {
        PlanningRequest request;
        uint64_t revision;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            condition_.wait(lock, [this] { return stopping_ || pending_.has_value(); });
            if (stopping_)
                return;
            request = std::move(*pending_);
            pending_.reset();
            revision = revision_;
            running_ = true;
        }
        PlanningResult result;
        try {
            result = compute_ ? compute_(request) : compute(request, revision);
        } catch (const std::exception& error) {
            result.failure_reason = error.what();
        } catch (...) {
            result.failure_reason = "unknown planning exception";
        }
        result.map_source_id = request.input.map_source_id;
        // 请求信封只用于调度。候选轨迹自身的版本不得被覆盖。
        if (result.plan && (result.plan->map_source_id != request.input.map_source_id ||
                               result.plan->goal_id != request.goal_id ||
                               result.plan->generation != request.generation ||
                               result.plan->request_id != request.request_id)) {
            result.plan.reset();
            result.code = PlanningResult::Code::FAILED;
            result.failure_reason = "candidate version mismatch";
        }
        result.goal_id = request.goal_id;
        result.generation = request.generation;
        result.request_id = request.request_id;
        result.action = request.action;
        result.input_stamp_s = request.input.odometry
                                   ? rclcpp::Time(request.input.odometry->header.stamp).seconds()
                                   : std::numeric_limits<double>::quiet_NaN();
        result.map_stamp_s = request.input.local_map
                                 ? request.input.local_map->snapshotStampSeconds()
                                 : std::numeric_limits<double>::quiet_NaN();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            running_ = false;
            if (!stopping_ && revision == revision_)
                result_ = std::move(result);
        }
    }
}

bool PathPlanner::cancelled(uint64_t revision) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stopping_ || revision != revision_;
}

PlanningResult PathPlanner::compute(const PlanningRequest& request, uint64_t revision) {
    PlanningResult result;
    const auto& input = request.input;
    if (!input.odometry || !input.prior_to_planning || !input.planning_to_prior ||
        !input.prior_query || !input.maps.planner.hard_cost) {
        result.failure_reason = "missing navigation snapshot";
        return result;
    }
    const auto& previous = request.previous;
    if (previous &&
        (previous->map_source_id != input.map_source_id || previous->goal_id != request.goal_id ||
            previous->generation != request.generation)) {
        result.failure_reason = "previous plan belongs to a different task";
        return result;
    }

    std::optional<PlannerConfig> tuning;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (std::exchange(tuning_pending_, false))
            tuning = config_;
    }
    if (tuning) {
        search_->updateCosts(tuning->search);
        local_->updateOptimizer(tuning->optimizer);
    }

    auto plan = std::make_shared<TrajectoryPlan>();
    plan->map_source_id = input.map_source_id;
    plan->local_revision = input.local_revision;
    plan->goal_id = request.goal_id;
    plan->generation = request.generation;
    plan->request_id = request.request_id;
    plan->terminal_goal = request.goal;
    if (request.action == PlanningAction::ESCAPE) {
        if (!local_->generateEscape(request, *plan)) {
            result.failure_reason = "escape generation failed";
            return result;
        }
    } else {
        double search_ms = std::numeric_limits<double>::quiet_NaN();
        if (request.action == PlanningAction::GLOBAL_AND_LOCAL || tuning) {
            auto path = std::make_shared<GlobalPath>();
            const auto start = std::chrono::steady_clock::now();
            if (!search_->plan(request, *path, [this, revision] { return cancelled(revision); })) {
                if (search_->lastGoalInvalid())
                    result.code = PlanningResult::Code::GOAL_INVALID;
                else if (search_->lastGoalBlockedRetryable())
                    result.code = PlanningResult::Code::GOAL_BLOCKED_RETRYABLE;
                result.failure_reason = "global search failed";
                return result;
            }
            search_ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                    .count();
            plan->global_path = std::move(path);
            plan->goal_shifted = search_->lastGoalShifted();
        } else if (previous) {
            plan->global_path = previous->global_path;
            plan->goal_shifted = previous->goal_shifted;
        }
        if (!plan->global_path || plan->global_path->size() < 2) {
            result.failure_reason = "missing accepted global route";
            return result;
        }
        if (plan->goal_shifted)
            plan->terminal_goal = plan->global_path->back();

        // 每次重规划都用同一份地图快照中的逆变换，定位修正不改变 map 中的目标和路线。
        GlobalPath route;
        route.reserve(plan->global_path->size());
        for (const auto& pose : *plan->global_path) {
            if (pose.header.frame_id != input.global_frame) {
                result.failure_reason = "invalid route frame";
                return result;
            }
            tf2::doTransform(pose, route.emplace_back(), input.planningTransform());
        }
        if (cancelled(revision) || !local_->planLocal(request, route, search_ms, *plan)) {
            result.failure_reason = "local planning failed";
            return result;
        }
    }
    if (!plan->trajectory || plan->trajectory->cmds.empty()) {
        result.failure_reason = "empty trajectory";
        return result;
    }
    result.plan = std::move(plan);
    result.code = PlanningResult::Code::SUCCESS;
    return result;
}

} // namespace mas2027_nav_executor
