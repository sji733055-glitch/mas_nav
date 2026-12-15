#pragma once

#include "interfaces/msg/chassis_command.hpp"
#include "mas2027_nav_executor/config.hpp"
#include "mas2027_nav_executor/environment/map_manager.hpp"
#include "mas2027_nav_executor/path_executor/path_executor.hpp"
#include "mas2027_nav_executor/task_manager/task_manager.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace mas2027_nav_executor {

class NavExecutorNode final : public rclcpp::Node {
public:
    NavExecutorNode();
    rclcpp::Node::SharedPtr plannerNode() const {
        return planning_node_;
    }

private:
    void setupNavigation();
    void setupInterfaces();
    void receiveMap(nav_grid::GridMap::ConstSharedPtr map, bool local);
    void updateAlignment();
    void receiveGoal(geometry_msgs::msg::PoseStamped::ConstSharedPtr goal);
    void controlTick();
    void publishCommand(const ExecutorOutput& output, const rclcpp::Time& stamp);

    NodeConfig config_;
    PlannerConfig planner_config_;
    TrackingConfig tracking_config_;
    rclcpp::Node::SharedPtr planning_node_;
    std::unique_ptr<PathPlanner> planner_;
    std::unique_ptr<TaskManager> tasks_;
    std::unique_ptr<PathExecutor> tracker_;

    // 两张图及 TF 对齐只由地图回调组更新。控制线程只取已准备好的快照。
    std::unique_ptr<MapManager> maps_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    rclcpp::CallbackGroup::SharedPtr map_group_;
    rclcpp::Subscription<nav_grid::GridMap>::SharedPtr local_sub_, global_sub_;
    rclcpp::TimerBase::SharedPtr transform_timer_;

    // 默认互斥回调组串行处理里程计、目标、任务状态和控制。
    nav_msgs::msg::Odometry::ConstSharedPtr odom_;
    uint64_t last_published_request_{0};
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Publisher<interfaces::msg::MpcPositionCommand>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
    rclcpp::Publisher<interfaces::msg::ChassisCommand>::SharedPtr chassis_command_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ready_service_;
    rclcpp::TimerBase::SharedPtr control_timer_;
};

} // namespace mas2027_nav_executor
