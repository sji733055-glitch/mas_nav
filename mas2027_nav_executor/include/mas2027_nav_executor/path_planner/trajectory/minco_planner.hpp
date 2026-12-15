#ifndef MINCO_PLANNER__MINCO_PLANNER_HPP_
#define MINCO_PLANNER__MINCO_PLANNER_HPP_

#include "mas2027_nav_executor/config.hpp"
#include "minco_core/header.hpp"
#include "mas2027_nav_executor/path_planner/planning_input.hpp"
#include "minco_core/performance/planner_performance_monitor.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include <limits>
#include <array>
#include <map>
#include <string>
#include <vector>

namespace minco_planner {

struct MincoSeed {
    geometry_utils::Trajectory position, yaw;
};

// 规划线程独占。局部规划器只消费本次 odom 路线和任务层接纳的热启动种子。
class MincoPlanner {
public:
    MincoPlanner(const rclcpp::Node::SharedPtr& node,
        const mas2027_nav_executor::NodeConfig& config,
        const mas2027_nav_executor::PlannerConfig& planner);
    ~MincoPlanner();
    void updateOptimizer(const MincoOptimizer::Config& optimizer);
    bool planLocal(const mas2027_nav_executor::PlanningRequest& request,
        const mas2027_nav_executor::GlobalPath& local_route, double global_search_ms,
        mas2027_nav_executor::TrajectoryPlan& output);
    bool generateEscape(const mas2027_nav_executor::PlanningRequest& request,
        mas2027_nav_executor::TrajectoryPlan& output);

private:
    rclcpp::Time nowTime() const;
    double nowSeconds() const;
    Eigen::Vector3d getCurrentSpeed() const;
    double getCurrentYawFromOdom() const;
    bool checkCollision(const geometry_utils::Trajectory& traj);
    traj_opt::Trajectory generateBackupTraj(const Eigen::Matrix3d& start_state);
    enum class PlanningState { COLD_START, HOT_START };

    // === Utility & Helper Functions ===
    PlanningState determinePlanningState(
        const geometry_msgs::msg::Pose& start_pose, const std::vector<Eigen::Vector3d>& new_path);

    void prepareColdStart(const geometry_msgs::msg::Pose& start_pose, Eigen::Matrix3d& start_state,
        const std::vector<Eigen::Vector3d>& sparse_path);

    void prepareHotStart(
        const geometry_msgs::msg::Pose& start_pose, double t_dur, Eigen::Matrix3d& start_state);

    void PTAllocation(const std::vector<Eigen::Vector3d>& sparse_path,
        const Eigen::Matrix3d& start_state, bool stop_at_local_end, PlanningState state,
        bool has_shifted_seed, const vec_Vec3f& shifted_waypoints, const VecDf& shifted_durations,
        vec_Vec3f& init_ps, VecDf& init_ts, VecDf& local_vmaxs) const;

    bool validateTrajectory(const traj_opt::Trajectory& traj,
        const Eigen::Vector3d& expected_end_pos,
        const std::vector<Eigen::Vector3d>& reference_path);

    /// 备份（急停）优化器安全盒（SFC）的 RViz 调试 marker；纯可视化，不参与约束构造与规划决策。
    void publishSafeCorridorBox(const PolyhedronH& poly);

    bool optimizeYaw(const Eigen::Matrix3d& start_state, const traj_opt::Trajectory& pos_traj,
        traj_opt::Trajectory& out_yaw_traj, PlanningState state,
        const geometry_msgs::msg::Pose& current_pose, double goal_yaw);

    mas2027_nav_executor::PlannerConfig config_;
    rclcpp::Node::WeakPtr node_;
    rclcpp::Logger logger_;
    std::string output_frame_;
    double motion_speed_limit_, sample_dt_s_;
    nav_msgs::msg::Odometry::ConstSharedPtr odom_;
    std::shared_ptr<const MincoSeed> seed_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr safe_corridor_pub_;
    PlannerPerformanceMonitor planner_perf_monitor_;
    std::unique_ptr<MincoOptimizer> minco_optimizer_;
    std::unique_ptr<traj_opt::BackupTrajOpt> backup_opt_;
    std::unique_ptr<traj_opt::YawTrajOpt> yaw_opt_;
    std::unique_ptr<LocalPathProcessor> local_path_processor_;
    std::unique_ptr<TrajectorySafetyChecker> safety_checker_;
    SimpleCorridorGenerator::Ptr corridor_gen_;

    // === State Variables & Caches ===
    uint32_t opt_trajectory_id_{0};
    uint64_t replan_failure_total_{0};
    std::map<std::string, uint64_t> replan_failure_counts_;
    std::unique_ptr<Visualizer> visualizer_;
    long long last_minco_perf_stamp_ns_{0};
    std::string last_validation_failure_reason_{"KINEMATIC_VIOLATION"};
};

} // namespace minco_planner

#endif // MINCO_PLANNER__MINCO_PLANNER_HPP_
