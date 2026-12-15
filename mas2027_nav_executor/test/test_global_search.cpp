#include <gtest/gtest.h>
#include "navigation_fixture.hpp"
#include "mas2027_nav_executor/config.hpp"
#include "mas2027_nav_executor/path_planner/search/global_path_searcher.hpp"

namespace mas2027_nav_executor::test {

class GlobalSearch : public ::testing::TestWithParam<bool> {
protected:
    void SetUp() override {
        SearchConfig config;
        config.use_smac = GetParam();
        config.tolerance = 0.3;
        config.minimum_clearance = 0.27;
        search.configure(config, rclcpp::get_logger("test_global_search"));
    }

    PlanningRequest request(int wall_half_length, double start_x, double goal_x) {
        auto global = grid("map", 1, 0, 10);
        for (int y = 30 - wall_half_length; y <= 30 + wall_half_length; ++y) {
            const auto index = y * global->width + 30;
            global->occupancy[index] = 100;
            global->esdf_m[index] = -0.05;
        }
        MapManager maps("map", "odom");
        maps.updateGlobal(global);
        maps.updateLocal(grid());
        // The observed start (0.5,0) in odom becomes (start_x,0) in map.
        maps.align(transform(start_x, -0.5, std::acos(-1.0) * 0.5));
        PlanningRequest result;
        result.input = maps.snapshot(odometry(0.5, 0));
        result.goal = goal(goal_x, 0);
        return result;
    }

    minco_planner::GlobalPathSearcher search;
};

TEST_P(GlobalSearch, RoutesAroundWallFromTransformedStart) {
    auto input = request(6, -1.0, 1.8);
    GlobalPath path;
    ASSERT_TRUE(search.plan(input, path, [] { return false; }));
    ASSERT_GT(path.size(), 2u);
    EXPECT_NEAR(path.front().pose.position.x, -1.0, 1e-9);
    EXPECT_NEAR(path.front().pose.position.y, 0.0, 1e-9);
    EXPECT_NEAR(path.back().pose.position.x, 1.8, 1e-9);
    bool detour = false;
    for (const auto& pose : path) {
        EXPECT_EQ(pose.header.frame_id, "map");
        EXPECT_EQ(pose.header.stamp.sec, 10);
        const auto& point = pose.pose.position;
        unsigned x, y;
        ASSERT_TRUE(input.input.prior_query->worldToMap(point.x, point.y, x, y));
        EXPECT_TRUE(input.input.prior_query->isFree(x, y));
        if (x == 30 && (y < 24 || y > 36))
            detour = true;
    }
    EXPECT_TRUE(detour);
}

TEST_P(GlobalSearch, CannotCrossFullWallEvenInsideGoalTolerance) {
    auto input = request(30, -0.1, 0.1);
    GlobalPath path;
    EXPECT_FALSE(search.plan(input, path, [] { return false; }));
    EXPECT_TRUE(path.empty());
}

TEST_P(GlobalSearch, CancelledSearchAndMapChangeDoNotLeakPreviousResult) {
    auto input = request(1, -1.0, 1.8);
    GlobalPath path;
    ASSERT_TRUE(search.plan(input, path, [] { return false; }));
    EXPECT_FALSE(search.plan(input, path, [] { return true; }));
    EXPECT_TRUE(path.empty());
    EXPECT_FALSE(search.plan(request(30, -1.0, 1.8), path, [] { return false; }));
    EXPECT_TRUE(path.empty());
    EXPECT_TRUE(search.plan(input, path, [] { return false; }));
    input.input.planning_to_prior.reset();
    EXPECT_FALSE(search.plan(input, path, [] { return false; }));
    EXPECT_TRUE(path.empty());
}

INSTANTIATE_TEST_SUITE_P(Backends, GlobalSearch, ::testing::Bool(),
    [](const ::testing::TestParamInfo<bool>& info) { return info.param ? "Smac" : "Astar"; });
} // namespace mas2027_nav_executor::test
