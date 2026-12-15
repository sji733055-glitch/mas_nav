#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "mas2027_nav_executor/path_executor/mpc/mpc_solver.hpp"

using namespace mas2027_nav_executor;
namespace {
MPCConfig config() {
    MPCConfig p;
    p.dt = 0.1;
    p.horizon = 20;
    p.obstacles.enable = true;
    p.obstacles.clearance = 0.5;
    p.obstacles.weight = 80.0;
    p.obstacles.iterations = 4;
    p.use_acc_constraints = true;
    p.ax_min = p.ay_min = -2.0;
    p.ax_max = p.ay_max = 2.0;
    return p;
}
std::vector<ReferencePoint> reference(const MPCConfig& p) {
    std::vector<ReferencePoint> result(p.horizon);
    for (int k = 0; k < p.horizon; ++k) {
        result[k].pos = {0.7 * (k + 1) * p.dt, 0.0};
        result[k].vel = {0.7, 0.0};
    }
    return result;
}
ObstacleSampler circle(double y) {
    return [y](const Eigen::Vector2d& p, double) {
        const Eigen::Vector2d delta = p - Eigen::Vector2d(0.7, y);
        const double norm = delta.norm();
        return ObstacleSample{true, norm - 0.15,
            norm > 1e-9 ? Eigen::Vector2d(delta / norm) : Eigen::Vector2d::Zero()};
    };
}
double minimum(const std::vector<State>& states, const ObstacleSampler& sample) {
    double d = std::numeric_limits<double>::infinity();
    for (size_t k = 1; k < states.size(); ++k)
        d = std::min(d, sample({states[k].x, states[k].y}, 0).distance);
    return d;
}
}
TEST(MpcObstacleCost, RepelsBothSidesAndRetainsMotionBounds) {
    for (double side : {-0.20, 0.20}) {
        auto p = config();
        auto baseline_config = p;
        baseline_config.obstacles.enable = false;
        MpcSolver baseline(baseline_config), avoidance(p);
        Control normal, safe;
        std::vector<State> before, after;
        const auto field = circle(side);
        ASSERT_TRUE(baseline.solve({}, reference(p), normal, &before));
        ASSERT_TRUE(avoidance.solve({}, reference(p), safe, &after, field));
        EXPECT_GT(minimum(after, field), minimum(before, field) + 0.10);
        EXPECT_LT(safe.vy * side, -1e-4);
        EXPECT_GT(safe.vx, 0.01);
        EXPECT_GT(avoidance.lastObstacleIterations(), 0);
        for (size_t k = 1; k < after.size(); ++k) {
            EXPECT_LE(std::abs(after[k].vx), 1.0 + 1e-7);
            EXPECT_LE(std::abs(after[k].vy), 1.0 + 1e-7);
            EXPECT_LE(std::abs(after[k].vx - after[k - 1].vx), 2.0 * p.dt + 1e-6);
            EXPECT_LE(std::abs(after[k].vy - after[k - 1].vy), 2.0 * p.dt + 1e-6);
        }
    }
}
TEST(MpcObstacleCost, FarFieldAndZeroWeightPreserveTracking) {
    auto p = config();
    auto off = p;
    off.obstacles.enable = false;
    MpcSolver baseline(off), far(p);
    const ObstacleSampler clear = [](const Eigen::Vector2d&, double) {
        return ObstacleSample{true, 3.0, Eigen::Vector2d::Zero()};
    };
    Control a, b;
    ASSERT_TRUE(baseline.solve({}, reference(p), a));
    ASSERT_TRUE(far.solve({}, reference(p), b, nullptr, clear));
    EXPECT_DOUBLE_EQ(a.vx, b.vx);
    EXPECT_DOUBLE_EQ(a.vy, b.vy);
    EXPECT_EQ(far.lastObstacleIterations(), 0);
    p.obstacles.weight = 0;
    MpcSolver zero(p);
    ASSERT_TRUE(zero.solve({}, reference(p), b));
    EXPECT_DOUBLE_EQ(a.vx, b.vx);
}
TEST(MpcObstacleCost, InvalidFieldDoesNotCommitControl) {
    auto p = config();
    MpcSolver solver(p);
    const Eigen::Vector3d anchor(0.1, 0.0, 0.0);
    solver.setLastControl(anchor);
    Control output;
    EXPECT_FALSE(solver.solve({}, reference(p), output));
    EXPECT_TRUE(solver.getLastControl().isApprox(anchor));
    EXPECT_FALSE(solver.solve({}, reference(p), output, nullptr,
        [](const Eigen::Vector2d&, double) { return ObstacleSample{}; }));
    EXPECT_TRUE(solver.getLastControl().isApprox(anchor));
    EXPECT_FALSE(
        solver.solve({}, reference(p), output, nullptr, [](const Eigen::Vector2d&, double) {
            return ObstacleSample{true, NAN, Eigen::Vector2d::UnitX()};
        }));
}
TEST(MpcObstacleCost, SymmetricCenterAndBlockedWallRemainFinite) {
    auto p = config();
    p.obstacles.iterations = 5;
    MpcSolver solver(p);
    Control output;
    std::vector<State> predicted;
    ASSERT_TRUE(solver.solve({}, reference(p), output, &predicted, circle(0.0)));
    EXPECT_TRUE(std::isfinite(output.vx) && std::isfinite(output.vy));
    EXPECT_GT(minimum(predicted, circle(0.0)), -0.14);
    MpcSolver wall(p);
    ASSERT_TRUE(
        wall.solve({}, reference(p), output, &predicted, [](const Eigen::Vector2d& point, double) {
            return ObstacleSample{true, 0.45 - point.x(), {-1.0, 0.0}};
        }));
    EXPECT_LT(predicted.back().x, 0.45);
}
