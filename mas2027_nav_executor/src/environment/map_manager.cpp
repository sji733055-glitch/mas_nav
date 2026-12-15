#include "mas2027_nav_executor/environment/map_manager.hpp"
#include <rclcpp/time.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace mas2027_nav_executor {

MapManager::MapManager(std::string global_frame, std::string odom_frame)
    : global_frame_(std::move(global_frame)), odom_frame_(std::move(odom_frame)) {}

bool MapManager::updateGlobal(nav_grid::GridMap::ConstSharedPtr map) {
    return update(global_, std::move(map), false);
}

bool MapManager::updateLocal(nav_grid::GridMap::ConstSharedPtr map) {
    return update(local_, std::move(map), true);
}

void MapManager::revoke() {
    std::lock_guard<std::mutex> lock(mutex_);
    prepared_ = {};
    prepared_.map_source_id = ++context_;
}

bool MapManager::update(Stream& stream, nav_grid::GridMap::ConstSharedPtr map, bool local) {
    const auto previous = stream.query;
    const bool same_source = previous && map && previous->grid().source_id == map->source_id;
    if (map && (stream.retired.count(map->source_id) ||
                   (same_source && map->revision <= previous->grid().revision)))
        return false;
    nav_grid::GridPtr next;
    try {
        next = std::make_shared<nav_grid::GridMapQuery>(std::move(map));
        if (next->grid().header.frame_id != (local ? odom_frame_ : global_frame_) ||
            (local && next->snapshotStampSeconds() <= 0.0))
            throw std::invalid_argument("unexpected map frame or zero observation stamp");
        if (local && same_source &&
            rclcpp::Time(next->grid().header.stamp) <= rclcpp::Time(previous->grid().header.stamp))
            return false;
    } catch (const std::invalid_argument&) {
        // 保留版本记录，拒绝迟到的旧帧。直到下一帧有效数据到达前都不能移动。
        stream.valid = false;
        revoke();
        throw;
    }
    if (previous && !same_source)
        stream.retired.insert(previous->grid().source_id);
    if (!same_source || !local)
        revoke();
    stream.query = std::move(next);
    stream.valid = true;
    return true;
}

void MapManager::align(const std::optional<geometry_msgs::msg::TransformStamped>& tf) {
    NavigationSnapshot next;
    next.frame = odom_frame_;
    next.global_frame = global_frame_;
    next.map_source_id = context_;
    if (global_.valid)
        next.prior_query = global_.query;
    if (local_.valid) {
        next.local_map = local_.query;
        next.local_revision = local_.query->grid().revision;
    }
    if (tf && next.local_map && next.prior_query && tf->header.frame_id == global_frame_ &&
        tf->child_frame_id == odom_frame_) {
        const auto& t = tf->transform.translation;
        const auto& q = tf->transform.rotation;
        const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        if (std::isfinite(norm) && norm > 1e-12 && std::isfinite(t.x) && std::isfinite(t.y) &&
            std::isfinite(t.z)) {
            // 地图、目标和路径使用同一个平面刚体变换。忽略高度、横滚和俯仰。
            const double yaw = tf2::getYaw(q);
            tf2::Quaternion rotation;
            rotation.setRPY(0.0, 0.0, yaw);
            const tf2::Transform planar(rotation, tf2::Vector3(t.x, t.y, 0.0));
            auto forward = *tf;
            forward.transform = tf2::toMsg(planar);
            auto inverse = forward;
            std::swap(inverse.header.frame_id, inverse.child_frame_id);
            inverse.transform = tf2::toMsg(planar.inverse());
            next.planning_to_prior = forward;
            next.prior_to_planning = inverse;
            // TF 重试或只更新时戳时不重复投影，距离变换始终在读锁外完成。
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (prepared_.prior_query == next.prior_query &&
                    prepared_.local_map == next.local_map && prepared_.planning_to_prior &&
                    prepared_.planning_to_prior->transform == forward.transform) {
                    next.maps = prepared_.maps;
                }
            }
            if (!next.maps.planner.hard_cost) {
                Eigen::Isometry2d alignment = Eigen::Isometry2d::Identity();
                alignment.linear() = Eigen::Rotation2Dd(yaw).toRotationMatrix();
                alignment.translation() = Eigen::Vector2d(t.x, t.y);
                next.maps = prepareNavigationMapViews(local_.query, global_.query, alignment);
            }
        }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    prepared_ = std::move(next);
}

NavigationSnapshot MapManager::snapshot(nav_msgs::msg::Odometry::ConstSharedPtr odometry) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto result = prepared_;
    result.odometry = std::move(odometry);
    return result;
}
} // namespace mas2027_nav_executor
