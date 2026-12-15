#pragma once
#include "mas2027_nav_executor/environment/map_manager.hpp"
#include "rclcpp/time.hpp"
#include <cmath>
#include <memory>

namespace mas2027_nav_executor::test {

inline nav_grid::GridMap::SharedPtr grid(
    std::string frame = "odom", uint64_t revision = 1, int stamp = 10, uint64_t source = 7) {
    auto map = std::make_shared<nav_grid::GridMap>();
    map->header.frame_id = std::move(frame);
    map->header.stamp.sec = stamp;
    map->revision = revision;
    map->source_id = source;
    map->resolution = 0.1;
    map->width = map->height = 61;
    map->origin_x = map->origin_y = -3.05;
    const auto size = map->width * map->height;
    map->occupancy.assign(size, 0);
    map->esdf_m.assign(size, 2.0);
    return map;
}

inline geometry_msgs::msg::TransformStamped transform(double x = 0, double y = 0, double yaw = 0) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = "odom";
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.rotation.w = std::cos(yaw / 2);
    tf.transform.rotation.z = std::sin(yaw / 2);
    return tf;
}

inline nav_msgs::msg::Odometry::SharedPtr odometry(double x = 0, double y = 0, int stamp = 10) {
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->header.frame_id = "odom";
    odom->child_frame_id = "base_link";
    odom->header.stamp.sec = stamp;
    odom->pose.pose.position.x = x;
    odom->pose.pose.position.y = y;
    odom->pose.pose.orientation.w = 1.0;
    return odom;
}

inline geometry_msgs::msg::PoseStamped goal(double x = 1, double y = 0) {
    geometry_msgs::msg::PoseStamped result;
    result.header.frame_id = "map";
    result.pose.position.x = x;
    result.pose.position.y = y;
    result.pose.orientation.w = 1;
    return result;
}

inline NavigationSnapshot readySnapshot() {
    MapManager manager("map", "odom");
    manager.updateGlobal(grid("map", 1, 0, 9));
    manager.updateLocal(grid());
    manager.align(transform());
    return manager.snapshot(odometry());
}
} // namespace mas2027_nav_executor::test
