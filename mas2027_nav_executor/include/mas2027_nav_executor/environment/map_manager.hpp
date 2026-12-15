#pragma once

#include "mas2027_nav_executor/environment/navigation_snapshot.hpp"
#include <mutex>
#include <unordered_set>

namespace mas2027_nav_executor {

// The mapping callback group writes both streams. Readers only copy completed snapshots.
class MapManager {
public:
    MapManager(std::string global_frame, std::string odom_frame);
    bool updateGlobal(nav_grid::GridMap::ConstSharedPtr map);
    bool updateLocal(nav_grid::GridMap::ConstSharedPtr map);
    void align(const std::optional<geometry_msgs::msg::TransformStamped>& odom_to_map);
    NavigationSnapshot snapshot(nav_msgs::msg::Odometry::ConstSharedPtr odometry) const;

private:
    struct Stream {
        nav_grid::GridPtr query;
        bool valid{false};
        std::unordered_set<uint64_t> retired;
    };
    bool update(Stream& stream, nav_grid::GridMap::ConstSharedPtr map, bool local);
    void revoke();
    const std::string global_frame_, odom_frame_;
    Stream global_, local_;
    uint64_t context_{0};
    mutable std::mutex mutex_;
    NavigationSnapshot prepared_;
};
} // namespace mas2027_nav_executor
