#pragma once

#include <string>
#include <limits>
#include "mas2027_nav_executor/common/trajectory_plan.hpp"
#include "mas2027_nav_executor/path_planner/planning_input.hpp"

namespace mas2027_nav_executor {

struct PlanningResult {
    enum class Code { SUCCESS, FAILED, GOAL_INVALID, GOAL_BLOCKED_RETRYABLE };
    // Identity of the complete local/prior source context, not a transport packet revision.
    uint64_t map_source_id{0};
    uint64_t goal_id{0};
    uint64_t generation{0};
    uint64_t request_id{0};
    PlanningAction action{PlanningAction::GLOBAL_AND_LOCAL};
    Code code{Code::FAILED};
    double input_stamp_s{std::numeric_limits<double>::quiet_NaN()};
    double map_stamp_s{std::numeric_limits<double>::quiet_NaN()};
    TrajectoryPlan::ConstPtr plan;
    std::string failure_reason;
};

} // namespace mas2027_nav_executor
