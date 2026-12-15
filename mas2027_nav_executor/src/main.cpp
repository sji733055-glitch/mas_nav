#include "mas2027_nav_executor/nav_executor_node.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<mas2027_nav_executor::NavExecutorNode>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 3);
        executor.add_node(node);
        executor.add_node(node->plannerNode());
        executor.spin();
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("nav_executor"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
