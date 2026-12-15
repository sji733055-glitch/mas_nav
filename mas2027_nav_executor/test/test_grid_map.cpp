#include <gtest/gtest.h>
#include <limits>
#include "navigation_fixture.hpp"
#include "mas2027_nav_executor/path_executor/monitoring/command_safety.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mas2027_nav_executor::test {

TEST(GridMapQuery, PreservesNativeFieldAndCellCentres) {
    auto map = grid("odom", 45);
    for (unsigned y = 0; y < map->height; ++y) {
        for (unsigned x = 0; x < map->width; ++x)
            map->esdf_m[y * map->width + x] = 0.1 * x + 0.2 * y;
    }
    nav_grid::GridMapQuery query(map);
    const auto sample = query.query({0.025, 0.075, 0.0});
    ASSERT_TRUE(sample.ok);
    EXPECT_EQ(sample.revision, 45u);
    EXPECT_NEAR(sample.distance, 9.175, 1e-9);
    EXPECT_NEAR(sample.gradient.x(), 1.0, 1e-9);
    EXPECT_NEAR(sample.gradient.y(), 2.0, 1e-9);
    EXPECT_DOUBLE_EQ(query.snapshotStampSeconds(), 10.0);
    double x, y;
    query.mapToWorld(60, 0, x, y);
    unsigned col, row;
    ASSERT_TRUE(query.worldToMap(x, y, col, row));
    EXPECT_EQ(col, 60u);
    EXPECT_EQ(row, 0u);
    EXPECT_TRUE(query.query({map->origin_x, map->origin_y, 0}).ok);
    EXPECT_EQ(query.query({-3.06, 0, 0}).status, nav_grid::QueryStatus::OUT_OF_MAP);
    EXPECT_EQ(query.query({NAN, 0, 0}).status, nav_grid::QueryStatus::NONFINITE_INPUT);
}

TEST(GridMapQuery, RejectsMalformedTransport) {
    EXPECT_THROW(nav_grid::GridMapQuery(nullptr), std::invalid_argument);
    auto broken = grid();
    broken->occupancy.pop_back();
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
    broken = grid();
    broken->esdf_m.clear();
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
    broken = grid();
    broken->terrain_labels.resize(5);
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
    broken = grid();
    broken->occupancy[0] = 50;
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
    broken = grid();
    broken->esdf_m[5] = NAN;
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
    broken = grid();
    broken->origin_theta = 0.2;
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
    broken = grid();
    broken->resolution = 0;
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
    broken = grid();
    broken->revision = 0;
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
    broken = grid();
    broken->occupancy[1] = 100; // A positive ESDF on a known obstacle is inconsistent.
    EXPECT_THROW((void)nav_grid::GridMapQuery(broken), std::invalid_argument);
}

TEST(MapManager, LateGlobalAndTransformDoNotRefreshObservation) {
    MapManager manager("map", "odom");
    ASSERT_TRUE(manager.updateLocal(grid()));
    manager.align(transform());
    EXPECT_FALSE(manager.snapshot(nullptr).maps.planner.hard_cost);
    ASSERT_TRUE(manager.updateGlobal(grid("map", 1, 0, 15)));
    manager.align(std::nullopt);
    EXPECT_FALSE(manager.snapshot(nullptr).maps.planner.hard_cost);
    auto tf = transform();
    manager.align(tf);
    const auto first = manager.snapshot(nullptr);
    ASSERT_TRUE(first.maps.planner.hard_cost);
    EXPECT_DOUBLE_EQ(first.prior_query->snapshotStampSeconds(), 0.);
    tf.header.stamp.sec = 77;
    manager.align(tf);
    const auto next = manager.snapshot(nullptr);
    EXPECT_EQ(next.maps.planner.hard_cost, first.maps.planner.hard_cost);
    EXPECT_EQ(next.maps.follower.soft_current_cost, first.maps.follower.soft_current_cost);
    EXPECT_EQ(next.priorTransform().header.stamp.sec, 77);
    EXPECT_DOUBLE_EQ(next.maps.follower.soft_current_cost->snapshotStampSeconds(), 10.);
    manager.align(std::nullopt);
    EXPECT_FALSE(manager.snapshot(nullptr).maps.planner.hard_cost);
    EXPECT_FALSE(manager.snapshot(nullptr).prior_to_planning);
    tf.transform.rotation.w = 0;
    manager.align(tf);
    EXPECT_FALSE(manager.snapshot(nullptr).planning_to_prior);
    tf = transform();
    tf.transform.translation.x = NAN;
    manager.align(tf);
    EXPECT_FALSE(manager.snapshot(nullptr).maps.follower.soft_current_cost);
    EXPECT_TRUE(first.maps.planner.hard_cost->query({0, 0, 0}).ok);
}

TEST(MapManager, ProjectsPriorAndSeparatesLiveObstacles) {
    auto global = grid("map");
    const auto wall = 40 + 30 * global->width;
    global->occupancy[wall] = 100;
    global->esdf_m[wall] = -.1;
    auto local = grid();
    const auto live = 35 + 30 * local->width;
    local->occupancy[live] = 100;
    local->esdf_m[live] = -.1;
    const auto unknown = 30 + 40 * local->width;
    local->occupancy[unknown] = -1;
    local->esdf_m[unknown] = -.1;
    MapManager manager("map", "odom");
    manager.updateGlobal(global);
    manager.updateLocal(local);
    manager.align(transform(1, 0, M_PI_2));
    const auto input = manager.snapshot(nullptr);
    const auto& hard = input.maps.planner.hard_cost;
    const auto& soft = input.maps.follower.soft_current_cost;
    ASSERT_TRUE(hard && soft);
    EXPECT_EQ(hard->value(30, 30), 254);
    EXPECT_TRUE(hard->isFree(35, 30));
    EXPECT_EQ(soft->value(35, 30), 254);
    EXPECT_LT(soft->query({0.5, 0, 0}).distance, 0.);
    EXPECT_EQ(hard->value(30, 40), 255);
    EXPECT_EQ(soft->value(30, 40), 255);
    EXPECT_LT(hard->query({0, 1, 0}).distance, 0.);
    geometry_msgs::msg::PoseStamped target;
    tf2::doTransform(goal(1, 1), target, input.planningTransform());
    EXPECT_EQ(target.header.frame_id, "odom");
    EXPECT_NEAR(target.pose.position.x, 1., 1e-8);
    EXPECT_NEAR(target.pose.position.y, 0., 1e-8);
    manager.align(transform());
    const auto updated = manager.snapshot(nullptr);
    EXPECT_NE(hard, updated.maps.planner.hard_cost);
    EXPECT_TRUE(updated.maps.planner.hard_cost->isFree(30, 30));
    EXPECT_FALSE(updated.maps.planner.hard_cost->isFree(40, 30));
    EXPECT_FALSE(hard->isFree(30, 30));
}

TEST(MapManager, PinsVersionsAndRetiresEarlierSources) {
    MapManager manager("map", "odom");
    manager.updateGlobal(grid("map", 1, 0, 55));
    manager.updateLocal(grid("odom", 8, 10));
    manager.align(transform());
    const auto first = manager.snapshot(odometry());
    EXPECT_FALSE(manager.updateLocal(grid("odom", 8, 11)));
    EXPECT_FALSE(manager.updateLocal(grid("odom", 9, 9)));
    EXPECT_FALSE(manager.updateLocal(grid("odom", 9, 10)));
    ASSERT_TRUE(manager.updateLocal(grid("odom", 10, 11)));
    manager.align(transform());
    const auto second = manager.snapshot(nullptr);
    EXPECT_EQ(second.map_source_id, first.map_source_id);
    EXPECT_EQ(second.local_revision, 10u);
    EXPECT_EQ(first.local_revision, 8u);
    EXPECT_DOUBLE_EQ(first.local_map->snapshotStampSeconds(), 10.);
    ASSERT_TRUE(manager.updateLocal(grid("odom", 1, 12, 99)));
    EXPECT_FALSE(manager.snapshot(nullptr).maps.planner.hard_cost);
    manager.align(transform());
    const auto restarted = manager.snapshot(nullptr);
    EXPECT_NE(restarted.map_source_id, second.map_source_id);
    EXPECT_FALSE(manager.updateLocal(grid("odom", 11, 13)));
    EXPECT_FALSE(manager.updateGlobal(grid("map", 1, 15, 55)));
    EXPECT_TRUE(manager.updateGlobal(grid("map", 2, 15, 55)));
    manager.align(transform());
    EXPECT_NE(restarted.map_source_id, manager.snapshot(nullptr).map_source_id);
    EXPECT_TRUE(manager.updateGlobal(grid("map", 1, 16, 56)));
    EXPECT_FALSE(manager.updateGlobal(grid("map", 3, 17, 55)));
}

TEST(MapManager, DistinguishesAdjacentNanosecondsAtRosEpoch) {
    MapManager manager("map", "odom");
    ASSERT_TRUE(manager.updateLocal(grid("odom", 1, 1'700'000'000)));
    auto newer = grid("odom", 2, 1'700'000'000);
    newer->header.stamp.nanosec = 1;
    EXPECT_TRUE(manager.updateLocal(newer));
    EXPECT_FALSE(manager.updateLocal(grid("odom", 3, 1'700'000'000)));
    manager.align(std::nullopt);
    EXPECT_EQ(manager.snapshot(nullptr).local_revision, 2u);
}

TEST(MapManager, InvalidInputRevokesPermissionUntilNextGoodFrame) {
    MapManager manager("map", "odom");
    manager.updateGlobal(grid("map", 1, 0));
    manager.updateLocal(grid());
    manager.align(transform());
    const auto first = manager.snapshot(nullptr);
    EXPECT_THROW(manager.updateLocal(grid("wrong", 2, 11)), std::invalid_argument);
    manager.align(transform());
    const auto rejected = manager.snapshot(nullptr);
    EXPECT_FALSE(rejected.local_map);
    EXPECT_NE(first.map_source_id, rejected.map_source_id);
    EXPECT_FALSE(manager.updateLocal(grid()));
    EXPECT_THROW(manager.updateLocal(grid("odom", 3, 0)), std::invalid_argument);
    ASSERT_TRUE(manager.updateLocal(grid("odom", 4, 12)));
    manager.align(transform());
    EXPECT_TRUE(manager.snapshot(nullptr).maps.follower.soft_current_cost);
}

TEST(CommandSafety, RequiresFreshAlignedMapAndClearCommand) {
    auto input = readySnapshot();
    auto environment = ExecutionEnvironment::fromSnapshot(input);
    auto check = [&](int sec) {
        return checkCommandSafety(environment, 0.28, 0.5, 0.05, State{}, Control{0.1, 0, 0},
            rclcpp::Time(sec, 0), nullptr, {});
    };
    EXPECT_EQ(check(10), ExecutorStatus::PUBLISHED);
    EXPECT_NE(check(11), ExecutorStatus::PUBLISHED);
    environment.planning_to_prior.reset();
    EXPECT_EQ(check(10), ExecutorStatus::MAP_UNAVAILABLE);
    environment = ExecutionEnvironment::fromSnapshot(input);
    auto obstacle = grid();
    std::fill(obstacle->occupancy.begin(), obstacle->occupancy.end(), 100);
    std::fill(obstacle->esdf_m.begin(), obstacle->esdf_m.end(), -0.1);
    environment.obstacles.soft_current_cost = std::make_shared<nav_grid::GridMapQuery>(obstacle);
    EXPECT_EQ(check(10), ExecutorStatus::DYNAMIC_BLOCKED);
}
} // namespace mas2027_nav_executor::test
