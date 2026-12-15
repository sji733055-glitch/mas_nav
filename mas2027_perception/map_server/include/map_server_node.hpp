#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "map_data/global_map.hpp"
#include <cstdint>
#include "map_server/msg/grid_map.hpp"
#include "map_data/local_map/local_map.hpp"
#include "config.hpp"
#include <deque>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace map_server {

// Publishes the static global map and the local map updated from point clouds.
class MapServerNode final : public rclcpp::Node {
public:
    explicit MapServerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    //全局地图
    GlobalMapConfig::Config global_cfg_;
    std::uint64_t global_source_id_{0};
    std::unique_ptr<map_data::GlobalMap> global_map_;
    rclcpp::Time global_map_load_time_{0};
    void load_nav_map();
    void publishGlobalMap() const;

    //局部地图
    LocalMapConfig::Config local_cfg_; //局部地图参数配置
    std::unique_ptr<map_data::LocalMap> local_map_;
    std::uint64_t local_source_id_{0};
    std::uint64_t local_revision_{0};
    void publishLocalMap(const rclcpp::Time& stamp);

    std::deque<nav_msgs::msg::Odometry::ConstSharedPtr> odom_buffer_;
    std::int64_t last_cloud_stamp_ns_{0};

    // ros相关
    rclcpp::Publisher<map_server::msg::GridMap>::SharedPtr global_map_pub_;
    rclcpp::Publisher<map_server::msg::GridMap>::SharedPtr local_map_pub_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;

    //回调
    void odomCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg);
    void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
};
} // namespace map_server
