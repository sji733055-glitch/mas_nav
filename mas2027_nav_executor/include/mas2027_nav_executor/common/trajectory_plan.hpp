#pragma once

#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/time.hpp"
#include "interfaces/msg/mpc_position_command.hpp"

namespace minco_planner {
struct MincoSeed;
}

namespace mas2027_nav_executor {

using GlobalPath = std::vector<geometry_msgs::msg::PoseStamped>;

// 一次规划结果的统一只读对象。任务层接纳后，控制层使用该版本。
struct TrajectoryPlan {
    using ConstPtr = std::shared_ptr<const TrajectoryPlan>;
    // Identity of the complete local/prior source context, not a transport packet revision.
    uint64_t map_source_id{0};
    uint64_t goal_id{0};
    uint64_t generation{0};
    uint64_t request_id{0};
    interfaces::msg::MpcPositionCommand::ConstSharedPtr trajectory;
    bool goal_shifted{false};
    geometry_msgs::msg::PoseStamped terminal_goal;
    std::shared_ptr<const GlobalPath> global_path; // map
    std::shared_ptr<const minco_planner::MincoSeed> seed; // 仅由已接纳版本传给下一次局部规划
    double sample_dt_s{0.0};                              // trajectory in odom
    uint64_t local_revision{0};
    double valid_until_s{0.0};

    // 同时满足发送时间、轨迹自身时域与超时上限。仿真时间回拨时也不重放。
    bool usableAt(double now_s, double timeout_s) const {
        if (!trajectory || trajectory->cmds.empty() || !std::isfinite(sample_dt_s) ||
            sample_dt_s <= 0.0 || !std::isfinite(valid_until_s) || now_s > valid_until_s)
            return false;
        const auto& stamp = trajectory->header.stamp;
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000)
            return false;
        const double age = now_s - rclcpp::Time(stamp).seconds();
        return age >= -1e-9 && age <= timeout_s;
    }
};

} // namespace mas2027_nav_executor
