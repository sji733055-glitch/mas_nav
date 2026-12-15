#include "config.hpp"
#include "map_data/local_map/local_map.hpp"

#include <initializer_list>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace {

struct ParameterNode {
    std::unordered_map<std::string, rclcpp::ParameterValue> values;

    bool has_parameter(const std::string& name) const {
        return values.count(name) != 0;
    }
    void declare_parameter(const std::string& name, const rclcpp::ParameterValue& value) {
        values.emplace(name, value);
    }
    template <typename T> bool get_parameter(const std::string& name, T& value) const {
        const auto it = values.find(name);
        if (it == values.end())
            return false;
        value = it->second.get<T>();
        return true;
    }
    rclcpp::Logger get_logger() const {
        return rclcpp::get_logger("local_map_config_test");
    }
};

class LocalMapProbe final : public map_data::LocalMap {
public:
    void observeVoxel(int z, bool occupied) {
        const map_data::Vec3i index(0, 0, z);
        occupancy_buffer_[getHashIndexFromGlobalIndex(index)] = occupied ? cfg_.l_hit : cfg_.l_miss;
        markDirtyColumn(index);
    }
};

TEST(LocalMapConfig, AppliesLoadedThresholdsToColumnProjection) {
    using Occupancy = map_data::Occupancy2D;
    const auto project =
        [](std::initializer_list<std::pair<int, bool>> voxels,
            const std::unordered_map<std::string, rclcpp::ParameterValue>& projection_params = {}) {
            auto node = std::make_shared<ParameterNode>();
            node->values["local_map.resolution"] = rclcpp::ParameterValue(0.0625);
            node->values["local_map.map_size"] =
                rclcpp::ParameterValue(std::vector<double>{0.0, 0.0, 0.5});
            for (const auto& [key, value] : projection_params) {
                node->values["local_map.projection." + key] = value;
            }
            LocalMapConfig::Config config;
            config.loadFromRosNode(node, "local_map");

            LocalMapProbe map;
            map.initLocalMap(config);
            for (const auto& [z, occupied] : voxels) {
                map.observeVoxel(z, occupied);
            }
            EXPECT_FALSE(
                map.updateLocalMap(PointCloud{}, map_data::Vec3f::Zero(), map_data::Vec3f::Zero()));
            return static_cast<Occupancy>(map.occupancy().at(0));
        };

    EXPECT_EQ(project({{0, true}}), Occupancy::UNKNOWN);
    EXPECT_EQ(project({{0, true}}, {{"min_observed_voxels", rclcpp::ParameterValue(1)}}),
        Occupancy::FREE);
    EXPECT_EQ(project({{0, false}, {1, false}}), Occupancy::FREE);

    const std::initializer_list<std::pair<int, bool>> surface{{0, true}, {1, true}};
    EXPECT_EQ(project(surface), Occupancy::FREE);
    EXPECT_EQ(project(surface, {{"surface_height_delta_max", rclcpp::ParameterValue(0.0)}}),
        Occupancy::OCCUPIED);

    // 占据高度差为 0.375 m，垂直占据比例为 0.5。
    const std::initializer_list<std::pair<int, bool>> tunnel{
        {-3, true}, {-1, true}, {1, true}, {3, true}};
    EXPECT_EQ(project(tunnel), Occupancy::FREE);
    EXPECT_EQ(project(tunnel, {{"wall_occupancy_ratio_min", rclcpp::ParameterValue(0.5)}}),
        Occupancy::OCCUPIED);
    EXPECT_EQ(project(tunnel, {{"wall_occupancy_ratio_min", rclcpp::ParameterValue(0.5)},
                                  {"wall_height_delta_min", rclcpp::ParameterValue(0.4375)}}),
        Occupancy::FREE);
    EXPECT_EQ(project(tunnel, {{"tunnel_height_delta_min", rclcpp::ParameterValue(0.4)}}),
        Occupancy::OCCUPIED);
    EXPECT_EQ(project(tunnel, {{"tunnel_height_delta_max", rclcpp::ParameterValue(0.3125)}}),
        Occupancy::OCCUPIED);
    EXPECT_EQ(project(tunnel, {{"tunnel_occupancy_ratio_max", rclcpp::ParameterValue(0.49)}}),
        Occupancy::OCCUPIED);

    const std::initializer_list<std::pair<int, bool>> below_range{
        {-4, true}, {-2, true}, {0, false}, {1, false}};
    EXPECT_EQ(project(below_range), Occupancy::OCCUPIED);
    EXPECT_EQ(project(below_range, {{"z_min", rclcpp::ParameterValue(-0.0625)}}), Occupancy::FREE);
    const std::initializer_list<std::pair<int, bool>> above_range{
        {-1, false}, {0, false}, {2, true}, {4, true}};
    EXPECT_EQ(project(above_range), Occupancy::OCCUPIED);
    EXPECT_EQ(project(above_range, {{"z_max", rclcpp::ParameterValue(0.0625)}}), Occupancy::FREE);
}

TEST(LocalMapConfig, ReportsValidObservationsEvenWhenProjectionIsUnchanged) {
    LocalMapConfig::Config config;
    config.loadFromRosNode(std::make_shared<ParameterNode>(), "local_map");
    map_data::LocalMap map;
    map.initLocalMap(config);
    const map_data::Vec3f center = map_data::Vec3f::Zero();
    PointCloud cloud;
    cloud.push_back(PclPoint(1.0F, 0.0F, 0.0F, 0.0F));
    ASSERT_TRUE(map.updateLocalMap(cloud, center, center));
    const auto before = map.occupancy();

    const map_data::Vec3f above(0.0, 0.0, config.virtual_ceil_height + 1.0);
    EXPECT_FALSE(map.updateLocalMap(cloud, above, center));
    cloud.front().x = 0.01F;
    EXPECT_FALSE(map.updateLocalMap(cloud, center, center));
    cloud.front().x = 1.0F;
    EXPECT_TRUE(map.updateLocalMap(cloud, center, center));
    EXPECT_EQ(map.occupancy(), before);
}

TEST(LocalMapConfig, LoadsDefaultsAndComputesSquaredDistances) {
    auto node = std::make_shared<ParameterNode>();
    LocalMapConfig::Config config;
    config.loadFromRosNode(node, "local_map");

    EXPECT_EQ(config.cloud_topic, "/cloud_registered_full");
    EXPECT_EQ(config.odom_topic, "/Odometry");
    EXPECT_EQ(config.map_pub_topic, "/local_map");
    EXPECT_EQ(config.frame_id, "odom");
    EXPECT_EQ(config.base_frame, "base_link");
    EXPECT_EQ(config.odom_buffer_size, 200);
    EXPECT_DOUBLE_EQ(config.odom_max_time_diff_s, 0.02);
    EXPECT_TRUE(config.sensor_offset.isZero());
    EXPECT_DOUBLE_EQ(config.projection.z_min, -0.25);
    EXPECT_DOUBLE_EQ(config.projection.z_max, 0.25);
    EXPECT_EQ(config.intensity_thresh, -1);
    EXPECT_EQ(config.point_filt_num, 2);
    EXPECT_EQ(config.raycast_num_threads, 4);
    EXPECT_DOUBLE_EQ(config.raycast_range_min, 0.3);
    EXPECT_DOUBLE_EQ(config.raycast_range_max, 10.0);
    EXPECT_DOUBLE_EQ(config.sqr_raycast_range_min, 0.09);
    EXPECT_DOUBLE_EQ(config.sqr_raycast_range_max, 100.0);
    EXPECT_DOUBLE_EQ(config.virtual_ground_height, -0.80);
    EXPECT_DOUBLE_EQ(config.virtual_ceil_height, 1.80);
}

TEST(LocalMapConfig, LoadsOverridesWithTheRequestedPrefix) {
    auto node = std::make_shared<ParameterNode>();
    node->values["custom.cloud_topic"] = rclcpp::ParameterValue("/test/cloud");
    node->values["custom.odom_topic"] = rclcpp::ParameterValue("/test/odom");
    node->values["custom.map_pub_topic"] = rclcpp::ParameterValue("/test/local_map");
    node->values["custom.frame_id"] = rclcpp::ParameterValue("test_odom");
    node->values["custom.base_frame"] = rclcpp::ParameterValue("test_base");
    node->values["custom.odom_buffer_size"] = rclcpp::ParameterValue(50);
    node->values["custom.odom_max_time_diff_s"] = rclcpp::ParameterValue(0.05);
    node->values["custom.sensor_offset"] =
        rclcpp::ParameterValue(std::vector<double>{0.1, -0.2, 0.3});
    node->values["custom.projection.z_min"] = rclcpp::ParameterValue(-0.125);
    node->values["custom.projection.z_max"] = rclcpp::ParameterValue(0.75);
    node->values["custom.intensity_thresh"] = rclcpp::ParameterValue(25);
    node->values["custom.point_filt_num"] = rclcpp::ParameterValue(3);
    node->values["custom.raycasting.num_threads"] = rclcpp::ParameterValue(8);
    node->values["custom.raycasting.ray_range"] =
        rclcpp::ParameterValue(std::vector<double>{0.5, 6.5});
    node->values["custom.virtual_ground_height"] = rclcpp::ParameterValue(-1.0);
    node->values["custom.virtual_ceil_height"] = rclcpp::ParameterValue(2.5);
    LocalMapConfig::Config config;
    config.loadFromRosNode(node, "custom");

    EXPECT_EQ(config.cloud_topic, "/test/cloud");
    EXPECT_EQ(config.odom_topic, "/test/odom");
    EXPECT_EQ(config.map_pub_topic, "/test/local_map");
    EXPECT_EQ(config.frame_id, "test_odom");
    EXPECT_EQ(config.base_frame, "test_base");
    EXPECT_EQ(config.odom_buffer_size, 50);
    EXPECT_DOUBLE_EQ(config.odom_max_time_diff_s, 0.05);
    EXPECT_TRUE(config.sensor_offset.isApprox(map_data::Vec3f(0.1, -0.2, 0.3)));
    EXPECT_DOUBLE_EQ(config.projection.z_min, -0.125);
    EXPECT_DOUBLE_EQ(config.projection.z_max, 0.75);
    EXPECT_EQ(config.intensity_thresh, 25);
    EXPECT_EQ(config.point_filt_num, 3);
    EXPECT_EQ(config.raycast_num_threads, 8);
    EXPECT_DOUBLE_EQ(config.raycast_range_min, 0.5);
    EXPECT_DOUBLE_EQ(config.raycast_range_max, 6.5);
    EXPECT_DOUBLE_EQ(config.sqr_raycast_range_min, 0.25);
    EXPECT_DOUBLE_EQ(config.sqr_raycast_range_max, 42.25);
    EXPECT_DOUBLE_EQ(config.virtual_ground_height, -1.0);
    EXPECT_DOUBLE_EQ(config.virtual_ceil_height, 2.5);
}

TEST(LocalMapConfig, RejectsEmptyPublicationTopic) {
    auto node = std::make_shared<ParameterNode>();
    node->values["local_map.map_pub_topic"] = rclcpp::ParameterValue("");
    LocalMapConfig::Config config;
    EXPECT_THROW(config.loadFromRosNode(node, "local_map"), std::invalid_argument);
}

TEST(LocalMapConfig, NormalizesNonPositiveCountsAndAllowsZeroMinimumRange) {
    for (const int count : {0, -2}) {
        auto node = std::make_shared<ParameterNode>();
        node->values["local_map.point_filt_num"] = rclcpp::ParameterValue(count);
        node->values["local_map.raycasting.num_threads"] = rclcpp::ParameterValue(count);
        node->values["local_map.raycasting.ray_range"] =
            rclcpp::ParameterValue(std::vector<double>{0.0, 5.0});
        LocalMapConfig::Config config;
        config.loadFromRosNode(node, "local_map");

        EXPECT_EQ(config.point_filt_num, 1);
        EXPECT_EQ(config.raycast_num_threads, 1);
        EXPECT_DOUBLE_EQ(config.sqr_raycast_range_min, 0.0);
        EXPECT_DOUBLE_EQ(config.sqr_raycast_range_max, 25.0);
    }
}

TEST(LocalMapConfig, RejectsInvalidRayRanges) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const std::vector<std::vector<double>> invalid_ranges = {{}, {0.3}, {0.3, 1.0, 2.0},
        {-0.1, 1.0}, {1.0, 1.0}, {2.0, 1.0}, {nan, 1.0}, {0.3, inf}, {0.3, 1.0e200}};
    for (const auto& range : invalid_ranges) {
        auto node = std::make_shared<ParameterNode>();
        node->values["local_map.raycasting.ray_range"] = rclcpp::ParameterValue(range);
        LocalMapConfig::Config config;
        EXPECT_THROW(config.loadFromRosNode(node, "local_map"), std::invalid_argument);
    }
}

TEST(LocalMapConfig, RejectsInvalidVirtualHeightRanges) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const std::vector<std::vector<double>> invalid_heights = {
        {1.0, 1.0}, {2.0, 1.0}, {nan, 1.8}, {-0.8, inf}};
    for (const auto& heights : invalid_heights) {
        auto node = std::make_shared<ParameterNode>();
        node->values["local_map.virtual_ground_height"] = rclcpp::ParameterValue(heights[0]);
        node->values["local_map.virtual_ceil_height"] = rclcpp::ParameterValue(heights[1]);
        LocalMapConfig::Config config;
        EXPECT_THROW(config.loadFromRosNode(node, "local_map"), std::invalid_argument);
    }
}

TEST(LocalMapConfig, RejectsInvalidProjectionHeightRanges) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const std::vector<std::pair<double, double>> invalid_heights = {
        {0.25, 0.25}, {0.5, -0.5}, {nan, 0.25}, {-0.25, nan}, {-inf, 0.25}, {-0.25, inf}};
    for (const auto& [z_min, z_max] : invalid_heights) {
        auto node = std::make_shared<ParameterNode>();
        node->values["local_map.projection.z_min"] = rclcpp::ParameterValue(z_min);
        node->values["local_map.projection.z_max"] = rclcpp::ParameterValue(z_max);
        LocalMapConfig::Config config;
        EXPECT_THROW(config.loadFromRosNode(node, "local_map"), std::invalid_argument);

        config.projection.z_min = z_min;
        config.projection.z_max = z_max;
        LocalMapProbe map;
        EXPECT_THROW(map.initLocalMap(config), std::invalid_argument);
    }
}

} // namespace
