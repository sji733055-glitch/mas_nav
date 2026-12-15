#include "map_server_node.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <cstddef>
#include <filesystem>
#include <functional>
#include <iterator>
#include <random>
#include <algorithm>
#include <cmath>
#include <exception>
#include <Eigen/Geometry>
#include <pcl_conversions/pcl_conversions.h>
namespace map_server {
namespace {
// 绝对时间先换算到整数纳秒，避免在秒制浮点数相减时丢掉边界和相邻时间戳。
std::int64_t stampNs(const builtin_interfaces::msg::Time& stamp) {
    if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000U)
        return 0;
    return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000LL + stamp.nanosec;
}
} // namespace

MapServerNode::MapServerNode(const rclcpp::NodeOptions& options) : Node("map_server", options) {
    //加载参数
    global_cfg_.loadFromRosNode(this, "global_map");
    //创建全局地图
    load_nav_map();

    std::mt19937_64 generator{std::random_device{}()};
    global_source_id_ = generator();

    global_map_pub_ = create_publisher<map_server::msg::GridMap>(
        global_cfg_.map_pub_topic, rclcpp::QoS(1).reliable().transient_local());

    //加载参数
    local_cfg_.loadFromRosNode(this, "local_map");
    local_source_id_ = generator();
    local_map_pub_ = create_publisher<map_server::msg::GridMap>(
        local_cfg_.map_pub_topic, rclcpp::QoS(1).reliable().transient_local());
    //创建局部地图类
    local_map_ = std::make_unique<map_data::LocalMap>();
    //初始化局部地图
    local_map_->initLocalMap(local_cfg_);
    //创建订阅者与回调
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(local_cfg_.odom_topic,
        rclcpp::SensorDataQoS().keep_last(100),
        std::bind(&MapServerNode::odomCallback, this, std::placeholders::_1));

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(local_cfg_.cloud_topic,
        rclcpp::SensorDataQoS().keep_last(1),
        std::bind(&MapServerNode::cloudCallback, this, std::placeholders::_1));

    // 初始化完成后只发布一次，Transient Local 为后加入的订阅者保留静态地图。
    publishGlobalMap();
}

void MapServerNode::load_nav_map() {
    auto path = std::filesystem::path(global_cfg_.nav_map_path);
    if (path.is_relative())
        path = std::filesystem::path(ament_index_cpp::get_package_share_directory("map_server")) /
               path;
    const auto filename = path.lexically_normal().string();
    global_map_ = std::make_unique<map_data::GlobalMap>(filename);
    global_map_load_time_ = now();
    const auto& geometry = global_map_->grid();
    RCLCPP_INFO(get_logger(), "Loaded %dx%d msgpack map at %.3f m/cell, origin=(%.6f, %.6f): %s",
        geometry.width(), geometry.height(), geometry.resolution(), geometry.originX(),
        geometry.originY(), filename.c_str());
}

void MapServerNode::publishGlobalMap() const {
    const auto& geometry = global_map_->grid();

    map_server::msg::GridMap message;

    message.header.frame_id = global_cfg_.frame_id;
    message.header.stamp = global_map_load_time_;

    message.source_id = global_source_id_;
    message.revision = 1; // 当前静态地图仅加载一次。

    message.width = static_cast<uint32_t>(geometry.width());
    message.height = static_cast<uint32_t>(geometry.height());
    message.resolution = geometry.resolution();

    message.origin_x = geometry.originX();
    message.origin_y = geometry.originY();
    message.origin_theta = 0.0; // 当前只支持轴对齐地图。

    message.occupancy = global_map_->occupancy();
    message.esdf_m = global_map_->esdf().distances();
    message.terrain_labels = global_map_->terrainLabels();

    global_map_pub_->publish(message);
}

void MapServerNode::publishLocalMap(const rclcpp::Time& stamp) {
    const auto& geometry = local_map_->grid();

    map_server::msg::GridMap message;
    message.header.frame_id = local_cfg_.frame_id;
    // 保留观测时间，避免将旧地图标记为新观测。
    message.header.stamp = stamp;
    message.source_id = local_source_id_;
    message.revision = ++local_revision_;
    message.width = static_cast<uint32_t>(geometry.width());
    message.height = static_cast<uint32_t>(geometry.height());
    message.resolution = geometry.resolution();
    message.origin_x = geometry.originX();
    message.origin_y = geometry.originY();
    message.origin_theta = 0.0;
    message.occupancy = local_map_->occupancy();
    message.esdf_m = local_map_->esdf().distances();
    // 局部投影只提供占据分类，terrain_labels 留空。
    local_map_pub_->publish(message);
}

void MapServerNode::odomCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    if (msg->header.frame_id != local_cfg_.frame_id ||
        msg->child_frame_id != local_cfg_.base_frame) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Unexpected odometry frames: %s -> %s", msg->header.frame_id.c_str(),
            msg->child_frame_id.c_str());
        return;
    }
    //提取时间戳与位姿信息
    const auto stamp = stampNs(msg->header.stamp);
    const auto& pose = msg->pose.pose;

    const map_data::Vec3f position(pose.position.x, pose.position.y, pose.position.z);
    const Eigen::Quaterniond rotation(
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);

    if (stamp <= 0 || !position.allFinite() || !rotation.coeffs().allFinite() ||
        !std::isfinite(rotation.norm()) || rotation.norm() < 1e-6) {
        return;
    }

    // 缓存中的时间戳保持递增。
    if (!odom_buffer_.empty() &&
        stamp <= stampNs(odom_buffer_.back()->header.stamp)) {
        return;
    }

    odom_buffer_.push_back(msg);
    while (odom_buffer_.size() > static_cast<std::size_t>(local_cfg_.odom_buffer_size)) {
        odom_buffer_.pop_front();
    }
}

void MapServerNode::cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    if (odom_buffer_.empty() || msg->data.empty()) {
        return;
    }

    // 当前输入要求是 LIO 已经转换到 odom 的完整点云。
    if (msg->header.frame_id != local_cfg_.frame_id) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Cloud frame is '%s', expected '%s'",
            msg->header.frame_id.c_str(), local_cfg_.frame_id.c_str());
        return;
    }
    const auto cloud_stamp = stampNs(msg->header.stamp);
    if (cloud_stamp <= last_cloud_stamp_ns_) {
        return;
    }

    // 缓存按时间递增，只需比较观测时刻两侧的里程计。距离相同优先选择较早一帧。
    auto matched = std::lower_bound(odom_buffer_.begin(), odom_buffer_.end(), cloud_stamp,
        [](const auto& odom, std::int64_t stamp) { return stampNs(odom->header.stamp) < stamp; });
    const auto difference = [cloud_stamp](const auto& odom) {
        return std::abs(stampNs(odom->header.stamp) - cloud_stamp);
    };
    if (matched != odom_buffer_.begin() &&
        (matched == odom_buffer_.end() || difference(*std::prev(matched)) <= difference(*matched))) {
        --matched;
    }
    const double time_diff_s = static_cast<double>(difference(*matched)) / 1.0e9;
    if (time_diff_s > local_cfg_.odom_max_time_diff_s) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Skip cloud: nearest odometry differs by %.9f s (limit %.9f s)",
            time_diff_s, local_cfg_.odom_max_time_diff_s);
        return;
    }

    const auto& pose = (*matched)->pose.pose;
    const map_data::Vec3f map_center(pose.position.x, pose.position.y, pose.position.z);

    Eigen::Quaterniond rotation(
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    rotation.normalize();

    // 雷达原点 = 底盘位置 + 旋转到 odom 的安装偏移。
    const map_data::Vec3f sensor_pos = map_center + rotation * local_cfg_.sensor_offset;

    PointCloud cloud;
    try {
        pcl::fromROSMsg(*msg, cloud);
    } catch (const std::exception& error) {
        RCLCPP_WARN(get_logger(), "Cloud conversion failed: %s", error.what());
        return;
    }

    if (cloud.empty()) {
        return;
    }

    // 点云已经在 odom 中，不再对点云施加底盘位姿变换。
    const bool has_updates = local_map_->updateLocalMap(cloud, sensor_pos, map_center);
    // 点云去重独立于地图发布，只有有效观测才能推进地图时间戳和版本。
    last_cloud_stamp_ns_ = cloud_stamp;
    if (has_updates) {
        publishLocalMap(msg->header.stamp);
    }
}
} // namespace map_server

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(map_server::MapServerNode)
