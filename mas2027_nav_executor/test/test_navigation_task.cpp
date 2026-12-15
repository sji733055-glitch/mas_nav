#include <gtest/gtest.h>
#include <chrono>
#include <future>
#include <thread>

#include "navigation_fixture.hpp"
#include "mas2027_nav_executor/task_manager/task_manager.hpp"

namespace mas2027_nav_executor::test {
namespace {
using namespace std::chrono_literals;

std::optional<PlanningResult> resultFrom(PathPlanner& planner) {
    const auto end = std::chrono::steady_clock::now() + 3s;
    do {
        if (auto result = planner.tryTakeResult())
            return result;
        std::this_thread::yield();
    } while (std::chrono::steady_clock::now() < end);
    return std::nullopt;
}

std::shared_ptr<TrajectoryPlan> candidate(const PlanningRequest& request) {
    auto plan = std::make_shared<TrajectoryPlan>();
    plan->goal_id = request.goal_id;
    plan->generation = request.generation;
    plan->request_id = request.request_id;
    plan->map_source_id = request.input.map_source_id;
    plan->local_revision = request.input.local_revision;
    plan->terminal_goal = request.goal;
    if (request.previous)
        plan->global_path = request.previous->global_path;
    else
        plan->global_path = std::make_shared<const GlobalPath>(GlobalPath{goal(0), request.goal});
    auto trajectory = std::make_shared<interfaces::msg::MpcPositionCommand>();
    trajectory->header = request.input.odometry->header;
    trajectory->cmds.resize(3);
    plan->trajectory = trajectory;
    plan->sample_dt_s = 0.05;
    plan->valid_until_s = 12;
    return plan;
}

PlanningResult success(const PlanningRequest& request) {
    PlanningResult result;
    result.code = PlanningResult::Code::SUCCESS;
    result.plan = candidate(request);
    return result;
}

TEST(NavigationInputs, ReadinessUsesSameConditionsAsGoalAdmissionWithoutChangingTask) {
    PathPlanner planner(success);
    TaskManager tasks(planner, {}, rclcpp::get_logger("input_check"));
    const rclcpp::Time now(10, 0);
    auto input = readySnapshot();
    ASSERT_TRUE(tasks.goalInputError(input, now).empty());
    auto check = [&](const char* expected) {
        EXPECT_EQ(tasks.goalInputError(input, now), expected);
        EXPECT_FALSE(tasks.acceptGoal(goal(), input, now));
        EXPECT_EQ(tasks.goalId(), 0u);
        EXPECT_FALSE(tasks.hasActiveGoal());
        input = readySnapshot();
    };
    input.prior_query.reset();
    check("global_map_unavailable");
    input.local_map.reset();
    check("local_map_unavailable");
    input.prior_to_planning.reset();
    check("tf_unavailable");
    input.odometry = odometry(0, 0, 9);
    check("odom_stale");
    auto wrong_frame = odometry();
    wrong_frame->child_frame_id = "base_footprint";
    input.odometry = wrong_frame;
    check("odom_child_frame_mismatch");
    auto local = grid("odom", 1, 9);
    input.local_map = std::make_shared<nav_grid::GridMapQuery>(local);
    check("local_map_stale");
    local = grid();
    local->occupancy[30 * local->width + 30] = -1;
    input.local_map = std::make_shared<nav_grid::GridMapQuery>(local);
    check("start_occupied_or_unknown");
    EXPECT_TRUE(tasks.acceptGoal(goal(), input, now));
}

TEST(PlanningWorker, CancelledInFlightAndSupersededPendingWorkCannotReturn) {
    std::promise<void> started, resume;
    auto release = resume.get_future();
    auto first = started.get_future();
    std::vector<uint64_t> computed;
    PathPlanner planner([&](const PlanningRequest& request) {
        computed.push_back(request.request_id);
        if (request.request_id == 1) {
            started.set_value();
            release.wait_for(3s);
        }
        return success(request);
    });
    PlanningRequest request;
    request.input = readySnapshot();
    request.goal = goal();
    request.request_id = 1;
    ASSERT_TRUE(planner.submit(request));
    ASSERT_EQ(first.wait_for(2s), std::future_status::ready);
    EXPECT_TRUE(planner.busy());
    planner.cancel();
    request.request_id = 2;
    ASSERT_TRUE(planner.submit(request));
    request.request_id = 3;
    ASSERT_TRUE(planner.submit(request));
    resume.set_value();
    const auto result = resultFrom(planner);
    ASSERT_TRUE(result && result->plan);
    EXPECT_EQ(result->plan->request_id, 3u);
    planner.stop();
    EXPECT_EQ(computed, (std::vector<uint64_t>{1, 3}));
    EXPECT_FALSE(planner.submit(request));
}

TEST(PlanningWorker, RefusesToRelabelPriorMapResults) {
    PathPlanner planner([](const PlanningRequest& request) {
        auto result = success(request);
        auto old = candidate(request);
        ++old->map_source_id;
        result.plan = old;
        return result;
    });
    PlanningRequest request;
    request.input = readySnapshot();
    ASSERT_TRUE(planner.submit(request));
    const auto result = resultFrom(planner);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, PlanningResult::Code::FAILED);
    EXPECT_FALSE(result->plan);
}

struct TaskTest : testing::Test {
    NavigationSnapshot input = readySnapshot();
    PathPlanner worker{success};
    TaskManager tasks{worker, {}, rclcpp::get_logger("task_test")};
    const rclcpp::Time start{10, 0, RCL_ROS_TIME};

    void queue() {
        ASSERT_TRUE(tasks.acceptGoal(goal(), input, start));
        tasks.tick(input, {}, start);
    }
    void follow() {
        queue();
        auto result = resultFrom(worker);
        ASSERT_TRUE(result);
        tasks.tick(input, std::move(result), start);
        ASSERT_EQ(tasks.state(), TaskManager::State::FOLLOWING);
        ASSERT_TRUE(tasks.acceptsPlan(tasks.trackingPlan()));
    }
};

TEST_F(TaskTest, GoalAndAcceptedRouteStayInMapAsLocalizationChanges) {
    follow();
    auto active = tasks.trackingPlan();
    ASSERT_NE(active, nullptr);
    auto changed = input;
    changed.planning_to_prior = transform(.3, 0);
    auto inverse = transform(-.3, 0);
    std::swap(inverse.header.frame_id, inverse.child_frame_id);
    changed.prior_to_planning = inverse;
    const rclcpp::Time next(10, 210000000, RCL_ROS_TIME);
    tasks.tick(changed, {}, next);
    auto result = resultFrom(worker);
    ASSERT_TRUE(result && result->plan);
    EXPECT_EQ(result->action, PlanningAction::LOCAL_ONLY);
    EXPECT_EQ(result->plan->global_path, active->global_path);
    EXPECT_EQ(result->plan->global_path->back().header.frame_id, "map");
    EXPECT_DOUBLE_EQ(result->plan->terminal_goal.pose.position.x, 1.);
    tasks.tick(changed, std::move(result), next);
    EXPECT_FALSE(tasks.acceptsPlan(active));
    changed.odometry = odometry(.7);
    tasks.tick(changed, {}, next);
    EXPECT_EQ(tasks.state(), TaskManager::State::IDLE);
    EXPECT_FALSE(tasks.trackingPlan());
    EXPECT_FALSE(worker.busy());
}

TEST_F(TaskTest, SupersedingGoalRejectsDeliveredOldResult) {
    queue();
    auto pending = resultFrom(worker);
    ASSERT_TRUE(pending && pending->plan);
    const auto generation = tasks.generation();
    ASSERT_TRUE(tasks.acceptGoal(goal(), input, start));
    EXPECT_EQ(generation, tasks.generation());
    ASSERT_TRUE(tasks.acceptGoal(goal(1.2), input, start));
    EXPECT_NE(generation, tasks.generation());
    tasks.tick(input, std::move(pending), start);
    EXPECT_FALSE(tasks.trackingPlan());
    auto result = resultFrom(worker);
    ASSERT_TRUE(result && result->plan);
    EXPECT_DOUBLE_EQ(result->plan->terminal_goal.pose.position.x, 1.2);
    tasks.tick(input, std::move(result), start);
    EXPECT_TRUE(tasks.acceptsPlan(tasks.trackingPlan()));
}

TEST_F(TaskTest, TransformLossAndMapRestartImmediatelyRevokeMovement) {
    follow();
    const auto old = tasks.trackingPlan();
    auto invalid = input;
    invalid.planning_to_prior.reset();
    tasks.tick(invalid, {}, start);
    EXPECT_FALSE(tasks.acceptsPlan(old));
    EXPECT_FALSE(tasks.trackingPlan());
    EXPECT_TRUE(tasks.hasActiveGoal());
    tasks.tick(input, {}, start);
    auto result = resultFrom(worker);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->action, PlanningAction::GLOBAL_AND_LOCAL);
    ++input.map_source_id;
    tasks.tick(input, std::move(result), start);
    EXPECT_FALSE(tasks.trackingPlan());
    result = resultFrom(worker);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->map_source_id, input.map_source_id);
    EXPECT_GT(result->generation, old->generation);
}

TEST_F(TaskTest, StaleObservationStopsAndCannotResumeWithNewOdometryAlone) {
    follow();
    input.odometry = odometry(0., 0., 11);
    const rclcpp::Time next(11, 0, RCL_ROS_TIME);
    tasks.tick(input, {}, next);
    EXPECT_FALSE(tasks.trackingPlan());
    EXPECT_FALSE(tasks.acceptGoal(goal(2), input, next));
    EXPECT_FALSE(worker.busy());
    EXPECT_FALSE(worker.tryTakeResult());
    input.local_map = std::make_shared<nav_grid::GridMapQuery>(grid("odom", 2, 11));
    tasks.tick(input, {}, next);
    auto result = resultFrom(worker);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->action, PlanningAction::GLOBAL_AND_LOCAL);
}

TEST_F(TaskTest, FreshInputDoesNotAuthorizeAStaleOrFutureCandidate) {
    queue();
    auto result = resultFrom(worker);
    ASSERT_TRUE(result);
    result->map_stamp_s = 9.;
    tasks.tick(input, std::move(result), start);
    EXPECT_FALSE(tasks.trackingPlan());
    ASSERT_TRUE(tasks.acceptGoal(goal(1.1), input, start));
    tasks.tick(input, {}, start);
    result = resultFrom(worker);
    ASSERT_TRUE(result && result->plan);
    auto plan = std::make_shared<TrajectoryPlan>(*result->plan);
    auto future = std::make_shared<interfaces::msg::MpcPositionCommand>(*plan->trajectory);
    future->header.stamp.sec = 11;
    plan->trajectory = future;
    result->plan = plan;
    tasks.tick(input, std::move(result), start);
    EXPECT_FALSE(tasks.trackingPlan());
}

TEST_F(TaskTest, TrackingFeedbackAppliesOnlyToCurrentPlan) {
    follow();
    auto plan = tasks.trackingPlan();
    auto copy = std::make_shared<TrajectoryPlan>(*plan);
    for (int i = 0; i < 4; ++i)
        tasks.reportExecution(copy, ExecutorStatus::DYNAMIC_BLOCKED);
    tasks.reportExecution(plan, ExecutorStatus::SOLVER_FAILED);
    tasks.reportExecution(plan, ExecutorStatus::PUBLISHED);
    tasks.tick(input, {}, start);
    EXPECT_TRUE(tasks.acceptsPlan(plan));
    for (int i = 0; i < 3; ++i)
        tasks.reportExecution(plan, ExecutorStatus::DYNAMIC_BLOCKED);
    tasks.tick(input, {}, start);
    EXPECT_FALSE(tasks.acceptsPlan(plan));
    EXPECT_FALSE(tasks.trackingPlan());
    auto result = resultFrom(worker);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->action, PlanningAction::GLOBAL_AND_LOCAL);
}

TEST_F(TaskTest, RejectsUnsafeGoalOrPose) {
    EXPECT_FALSE(tasks.acceptGoal(goal(12), input, start));
    auto bad = goal();
    bad.pose.orientation.w = 0;
    EXPECT_FALSE(tasks.acceptGoal(bad, input, start));
    auto invalid = odometry();
    invalid->twist.twist.linear.x = NAN;
    input.odometry = invalid;
    EXPECT_FALSE(tasks.acceptGoal(goal(), input, start));
    input.odometry = odometry();
    auto wall = grid("map");
    wall->occupancy[30 * wall->width + 40] = 100;
    wall->esdf_m[30 * wall->width + 40] = -.1;
    input.prior_query = std::make_shared<nav_grid::GridMapQuery>(wall);
    EXPECT_FALSE(tasks.acceptGoal(goal(), input, start));
    EXPECT_EQ(tasks.state(), TaskManager::State::IDLE);
}
} // namespace
} // namespace mas2027_nav_executor::test
