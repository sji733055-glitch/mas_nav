#pragma once

#include <string>

#include <Eigen/Core>
#include "mas2027_nav_executor/path_executor/state/execution_state.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"

namespace mas2027_nav_executor {

struct TrackingMonitorParams {
    double odom_timeout_s{};
    double trajectory_timeout_s{};
};

// 沿用执行器状态；这里的 PUBLISHED 表示检查通过，实际发布由节点完成。
struct TrackingReport {
    ExecutorStatus status{ExecutorStatus::PUBLISHED};
    const char* reason{"none"};
    double value{};
    double threshold{};

    bool ready() const {
        return status == ExecutorStatus::PUBLISHED;
    }
};

struct TrackingDeviation {
    double position_error_m{};
    double velocity_error_m_s{};
};

// 只负责检查和报告；MPC 状态复位、停车及重规划仍由原调用方决定。
class TrackingMonitor final {
public:
    explicit TrackingMonitor(TrackingMonitorParams params) : params_(params) {}

    TrackingReport checkInput(const ExecutorInput& input) const;
    TrackingReport checkState(
        const Eigen::Vector3d& pose_xy_yaw, const Eigen::Vector3d& velocity_xy_omega) const;
    TrackingReport checkTrajectory(const ExecutorInput& input) const;

    static TrackingDeviation measureDeviation(const Eigen::Vector3d& measured_position,
        const Eigen::Vector3d& measured_velocity, const Eigen::Vector3d& reference_position,
        const Eigen::Vector3d& reference_velocity);

    // 统一原节点的执行失败日志；保留原状态分支、文本和 2 s 节流。
    static void logStatus(const TrackingReport& report, const rclcpp::Logger& logger,
        rclcpp::Clock& clock, const std::string& odom_frame);

private:
    TrackingMonitorParams params_;
};

} // namespace mas2027_nav_executor
