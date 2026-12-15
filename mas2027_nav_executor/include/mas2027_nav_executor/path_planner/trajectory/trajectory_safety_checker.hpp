#ifndef MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_
#define MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_

#include "minco_core/header.hpp"

namespace minco_planner {

class TrajectorySafetyChecker {
public:
    void configure(double sample_dt, rclcpp::Logger logger);
    void setQuery(nav_grid::QueryPtr dynamic_query);
    bool checkPoint(const Eigen::Vector3d& pos, double check_dist) const;
    /// 发布前整条轨迹检查：near_field 以内按“不比起点实测净空更差”，其余按 check_dist。
    bool checkTrajectory(
        const traj_opt::Trajectory& traj, double check_dist, double near_field) const;
    double getDistance(const Eigen::Vector3d& pos) const;
    bool projectOutOfObstacle(Eigen::Vector3d& pos, double margin) const;

private:
    bool ensureQueryAvailable() const;

    nav_grid::QueryPtr dynamic_query_;
    double sample_dt_{0.05};
    rclcpp::Logger logger_{rclcpp::get_logger("TrajectorySafetyChecker")};
};

} // namespace minco_planner

#endif // MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_
