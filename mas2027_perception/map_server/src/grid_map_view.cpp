#include <cmath>
#include <memory>
#include <string>

#include "map_server/msg/grid_map.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {
// 只在 RViz 查看时启动。保留原始占据值、原点和观测时间，导航直接订阅 GridMap。
using Grid = map_server::msg::GridMap;
using Display = nav_msgs::msg::OccupancyGrid;

auto displayLayer(rclcpp::Node& node, const std::string& layer) {
    const auto input = node.declare_parameter(layer + "_map.map_pub_topic", "/" + layer + "_map");
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    auto publisher = node.create_publisher<Display>("~/" + layer, qos);
    return node.create_subscription<Grid>(input, qos, [publisher](Grid::ConstSharedPtr grid) {
        if (!grid->width || !grid->height ||
            grid->occupancy.size() != static_cast<size_t>(grid->width) * grid->height ||
            !std::isfinite(grid->resolution) || grid->resolution <= 0.0)
            return;
        auto msg = std::make_unique<Display>();
        msg->header = grid->header;
        msg->info.map_load_time = grid->header.stamp;
        msg->info.width = grid->width;
        msg->info.height = grid->height;
        msg->info.resolution = static_cast<float>(grid->resolution);
        auto& origin = msg->info.origin;
        origin.position.x = grid->origin_x;
        origin.position.y = grid->origin_y;
        origin.orientation.z = std::sin(grid->origin_theta * 0.5);
        origin.orientation.w = std::cos(grid->origin_theta * 0.5);
        msg->data = grid->occupancy;
        publisher->publish(std::move(msg));
    });
}
} // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("grid_map_view");
    auto global = displayLayer(*node, "global");
    auto local = displayLayer(*node, "local");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
