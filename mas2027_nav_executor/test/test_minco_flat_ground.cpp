#include <gtest/gtest.h>

#include "mas2027_nav_executor/path_planner/trajectory/minco_optimizer.hpp"

namespace {
class FlatWallMap final : public nav_grid::MapQueryInterface {
public:
    mutable int queries{0};
    mutable int resolution_queries{0};

    bool worldToMap(double x, double y, unsigned int& mx, unsigned int& my) const override {
        if (x < -10 || y < -10 || x >= 10 || y >= 10)
            return false;
        mx = static_cast<unsigned int>((x + 10) / 0.1);
        my = static_cast<unsigned int>((y + 10) / 0.1);
        return true;
    }
    void mapToWorld(unsigned int mx, unsigned int my, double& x, double& y) const override {
        x = -10 + (mx + 0.5) * 0.1;
        y = -10 + (my + 0.5) * 0.1;
    }
    unsigned int sizeX() const override {
        return 200;
    }
    unsigned int sizeY() const override {
        return 200;
    }
    double resolution() const override {
        ++resolution_queries;
        return 0.1;
    }
    double originX() const override {
        return -10;
    }
    double originY() const override {
        return -10;
    }
    uint8_t value(unsigned int x, unsigned int y) const override {
        return isFree(x, y) ? 0 : 254;
    }
    const unsigned char* values() const override {
        return nullptr;
    }
    bool isValid(unsigned int x, unsigned int y) const override {
        return x < 200 && y < 200;
    }
    bool isFree(unsigned int x, unsigned int y) const override {
        return isValid(x, y) && y >= 100;
    }
    nav_grid::QueryResult query(const Eigen::Vector3d& p) const override {
        ++queries;
        nav_grid::QueryResult result;
        result.ok = p.allFinite();
        result.status =
            result.ok ? nav_grid::QueryStatus::OK : nav_grid::QueryStatus::NONFINITE_INPUT;
        result.distance = p.y();
        result.gradient = Eigen::Vector3d::UnitY();
        return result;
    }
    bool evaluate(
        const Eigen::Vector3d& p, double& distance, Eigen::Vector3d& gradient) const override {
        const auto result = query(p);
        distance = result.distance;
        gradient = result.gradient;
        return result.ok;
    }
};

TEST(MincoFlatGround, TwoStageUsesOnlyDistanceFieldAndKeepsTrajectoryPlanar) {
    minco_planner::MincoOptimizer::Config config;
    config.max_vel = 2.0;
    config.max_acc = 5.0;
    config.rho = 5.0;
    config.print_optimizer_log = false;
    config.magnitudeBounds.resize(3);
    config.magnitudeBounds << 0.45, 2.0, 5.0;
    config.penaltyWeights.resize(5);
    config.penaltyWeights << 50000.0, 1000.0, 1000.0, 0.0, 50.0;
    minco_planner::MincoOptimizer optimizer(config);
    const auto map = std::make_shared<FlatWallMap>();
    optimizer.setMap(map);
    const std::vector<Eigen::Vector3d> waypoints{{0, 0.8, 0}, {1, 0.1, 0}, {2, 0.8, 0}};
    Eigen::Matrix3d start = Eigen::Matrix3d::Zero(), end = Eigen::Matrix3d::Zero();
    start.col(0) = waypoints.front();
    end.col(0) = waypoints.back();
    Eigen::VectorXd speeds = Eigen::VectorXd::Constant(2, config.max_vel);
    geometry_utils::Trajectory trajectory;
    ASSERT_TRUE(
        std::isfinite(optimizer.optimizeTwoStage(waypoints, start, end, speeds, trajectory)));
    EXPECT_GT(map->queries, 0);
    EXPECT_GT(map->resolution_queries, 0);
    EXPECT_EQ(optimizer.lastQueryFailureCount(), 0U);
    const double duration = trajectory.getTotalDuration();
    ASSERT_GT(duration, 0.0);
    EXPECT_LT((trajectory.getPos(0.0) - waypoints.front()).norm(), 1e-6);
    EXPECT_LT((trajectory.getPos(duration) - waypoints.back()).norm(), 1e-6);
    for (int i = 0; i <= 100; ++i) {
        const auto p = trajectory.getPos(duration * i / 100.0);
        EXPECT_TRUE(p.allFinite());
        EXPECT_NEAR(p.z(), 0.0, 1e-8);
        EXPECT_GT(p.y(), 0.40);
    }
}
} // namespace
