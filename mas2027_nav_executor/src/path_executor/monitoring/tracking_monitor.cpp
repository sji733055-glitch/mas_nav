#include "mas2027_nav_executor/path_executor/monitoring/tracking_monitor.hpp"

#include <cmath>

#include "rclcpp/rclcpp.hpp"

namespace mas2027_nav_executor {

TrackingReport TrackingMonitor::checkInput(const ExecutorInput& input) const {
    if (!input.allow_motion)
        return {ExecutorStatus::WAITING_INPUT, "motion_not_allowed"};
    if (!input.plan || !input.plan->trajectory || !input.odom ||
        input.plan->trajectory->cmds.empty())
        return {ExecutorStatus::WAITING_INPUT, "input_missing"};

    if (input.plan->map_source_id != input.environment.map_source_id)
        return {ExecutorStatus::WAITING_INPUT, "map_source_changed"};
    if (input.odom->child_frame_id != kCommandFrame)
        return {ExecutorStatus::WAITING_INPUT, "odom_child_frame_mismatch"};

    const double odom_age =
        std::abs((input.stamp - rclcpp::Time(input.odom->header.stamp)).seconds());
    if (odom_age > params_.odom_timeout_s)
        return {ExecutorStatus::WAITING_INPUT, "odom_stale", odom_age, params_.odom_timeout_s};

    const auto& q = input.odom->pose.pose.orientation;
    const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(norm_squared) || norm_squared <= 1e-12)
        return {ExecutorStatus::WAITING_INPUT, "orientation_invalid", norm_squared, 1e-12};
    return {};
}

TrackingReport TrackingMonitor::checkState(
    const Eigen::Vector3d& pose_xy_yaw, const Eigen::Vector3d& velocity_xy_omega) const {
    if (!pose_xy_yaw.allFinite() || !velocity_xy_omega.allFinite())
        return {ExecutorStatus::WAITING_INPUT, "state_invalid"};
    return {};
}

TrackingReport TrackingMonitor::checkTrajectory(const ExecutorInput& input) const {
    if (!input.plan || !input.plan->trajectory)
        return {ExecutorStatus::WAITING_INPUT, "input_missing"};

    if (!input.plan->usableAt(input.stamp.seconds(), params_.trajectory_timeout_s))
        return {ExecutorStatus::TRAJECTORY_STALE, "trajectory_stale"};
    return {};
}

TrackingDeviation TrackingMonitor::measureDeviation(const Eigen::Vector3d& measured_position,
    const Eigen::Vector3d& measured_velocity, const Eigen::Vector3d& reference_position,
    const Eigen::Vector3d& reference_velocity) {
    return {(measured_position - reference_position).norm(),
        (measured_velocity - reference_velocity).norm()};
}

void TrackingMonitor::logStatus(const TrackingReport& report, const rclcpp::Logger& logger,
    rclcpp::Clock& clock, const std::string& odom_frame) {
    if (report.status == ExecutorStatus::REFERENCE_FAILED) {
        RCLCPP_WARN_THROTTLE(logger, clock, 2000, "Braking: trajectory cannot be expressed in %s",
            odom_frame.c_str());
    } else if (report.status == ExecutorStatus::SOLVER_FAILED) {
        RCLCPP_WARN_THROTTLE(logger, clock, 2000, "Braking: MPC solve failed");
    } else if (report.status == ExecutorStatus::MAP_UNAVAILABLE ||
               report.status == ExecutorStatus::DYNAMIC_BLOCKED) {
        RCLCPP_WARN_THROTTLE(logger, clock, 2000,
            "Braking: %s (reason=%s value=%.3f threshold=%.3f)",
            report.status == ExecutorStatus::MAP_UNAVAILABLE
                ? "required cost map or map transform unavailable"
                : "current dynamic obstacle intersects the MPC reference horizon",
            report.reason, report.value, report.threshold);
    }
}

} // namespace mas2027_nav_executor
