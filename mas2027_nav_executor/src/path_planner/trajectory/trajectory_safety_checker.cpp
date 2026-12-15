#include "mas2027_nav_executor/path_planner/trajectory/trajectory_safety_checker.hpp"

#include "data_structure/base/trajectory.h"
#include "mas2027_nav_executor/common/clearance_gate.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace minco_planner {

void TrajectorySafetyChecker::configure(double sample_dt, rclcpp::Logger logger) {
    sample_dt_ = sample_dt > 1e-6 ? sample_dt : 0.05;
    logger_ = logger;
}

void TrajectorySafetyChecker::setQuery(nav_grid::QueryPtr dynamic_query) {
    dynamic_query_ = std::move(dynamic_query);
}

bool TrajectorySafetyChecker::ensureQueryAvailable() const {
    if (dynamic_query_) {
        return true;
    }
    RCLCPP_ERROR_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 1000,
        "[MincoPlanner] local map query is unavailable "
        "for trajectory safety check.");
    return false;
}

bool TrajectorySafetyChecker::checkPoint(const Eigen::Vector3d& pos, double check_dist) const {
    // 先按 layer 致命/膨胀代价否决，再比 局部图 净空与 check_dist（已扣除
    // inflation_radius）。
    if (!ensureQueryAvailable()) {
        return false;
    }

    unsigned int mx = 0;
    unsigned int my = 0;
    if (!dynamic_query_->worldToMap(pos.x(), pos.y(), mx, my)) {
        return false;
    }
    const unsigned char cost = dynamic_query_->value(mx, my);
    if (cost == kLethalCost || cost == kInscribedCost) {
        return false;
    }
    double esdf_dist = 0.0;
    Eigen::Vector3d esdf_grad = Eigen::Vector3d::Zero();
    const auto query = dynamic_query_->query(pos);
    if (!query.ok) {
        RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 1000,
            "[MincoPlanner] Trajectory safety query failed: %s",
            nav_grid::queryStatusName(query.status));
        return false;
    }
    esdf_dist = query.distance;
    esdf_grad = query.gradient;
    (void)esdf_grad;
    const bool finite_clearance = std::isfinite(esdf_dist);
    const bool clearance_ok =
        finite_clearance &&
        esdf_dist + mas2027_nav_executor::kClearanceComparisonTolerance >= check_dist;
    if (finite_clearance && !clearance_ok) {
        RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
            "Trajectory clearance %.3f m below required %.3f m at (%.2f, %.2f)", esdf_dist,
            check_dist, pos.x(), pos.y());
    }
    return clearance_ok;
}

bool TrajectorySafetyChecker::checkTrajectory(
    const traj_opt::Trajectory& traj, double check_dist, double near_field) const {
    if (!ensureQueryAvailable()) {
        return false;
    }

    const double dur = traj.getTotalDuration();
    if (!(std::isfinite(dur) && dur > 1e-6)) {
        return true;
    }

    // 近场判据：起点处的实测净空是“机器人现在到底有多近”的权威值。拿不到就不放宽。
    const Eigen::Vector3d start_pos = traj.getPos(0.0);
    double start_clearance = 0.0;
    bool start_clearance_ok = false;
    if (near_field > 1e-6) {
        const auto start_query = dynamic_query_->query(start_pos);
        if (start_query.ok) {
            start_clearance = start_query.distance;
            start_clearance_ok = true;
        } else {
            // 起点查不到净空（如
            // OUT_OF_MAP）不等于轨迹不安全：只关闭近场放宽，逐点完整判据仍生效。
            RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 1000,
                "[MincoPlanner] Near-field clearance query failed: "
                "%s; near-field relaxation disabled for this check",
                nav_grid::queryStatusName(start_query.status));
        }
    }

    const auto gate = mas2027_nav_executor::makeClearanceRequirement(
        check_dist, near_field, start_clearance, start_clearance_ok);
    // 沿轨迹累积弧长：近场是按「离起点多远」划分的，不是按时间。
    double arc = 0.0;
    Eigen::Vector3d previous = start_pos;
    if (!checkPoint(previous, gate.requiredAt(arc))) {
        return false;
    }
    for (double t = sample_dt_; t <= dur; t += sample_dt_) {
        const Eigen::Vector3d pos = traj.getPos(t);
        arc += (pos - previous).norm();
        previous = pos;
        if (!checkPoint(pos, gate.requiredAt(arc))) {
            return false;
        }
    }
    const Eigen::Vector3d last = traj.getPos(dur);
    arc += (last - previous).norm();
    return checkPoint(last, gate.requiredAt(arc));
}

double TrajectorySafetyChecker::getDistance(const Eigen::Vector3d& pos) const {
    if (!dynamic_query_) {
        return 0.0;
    }
    double dist = 0.0;
    Eigen::Vector3d grad = Eigen::Vector3d::Zero();
    const auto query = dynamic_query_->query(pos);
    dist = query.distance;
    grad = query.gradient;
    (void)grad;
    return query.ok ? dist : std::numeric_limits<double>::quiet_NaN();
}

bool TrajectorySafetyChecker::projectOutOfObstacle(Eigen::Vector3d& pos, double margin) const {
    if (!dynamic_query_) {
        return false;
    }
    double esdf_dist = 0.0;
    Eigen::Vector3d esdf_grad = Eigen::Vector3d::Zero();
    const auto query = dynamic_query_->query(pos);
    if (!query.ok) {
        return false;
    }
    esdf_dist = query.distance;
    esdf_grad = query.gradient;
    if (esdf_dist < 0.0 && esdf_grad.norm() > 1e-6) {
        pos += (margin - esdf_dist) * esdf_grad.normalized();
        return true;
    }
    return false;
}

} // namespace minco_planner
