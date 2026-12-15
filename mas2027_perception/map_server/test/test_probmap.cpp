#include "map_data/local_map/probmap.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>

#include <gtest/gtest.h>

namespace {
using map_data::Vec3f;
using map_data::Vec3i;

class ProbMapProbe final : public map_data::ProbMap {
public:
    ProbMapProbe(const Vec3f& map_size_d, double resolution) {
        cfg_.map_size_d = map_size_d;
        cfg_.resolution = resolution;
        cfg_.resetMapSize();
        initProbMap();
    }
    explicit ProbMapProbe(const LocalMapConfig::Config& config) {
        cfg_ = config;
        initProbMap();
    }

    std::size_t cellCount() const { return occupancy_buffer_.size(); }
    bool allUnknown() const {
        return std::all_of(occupancy_buffer_.begin(), occupancy_buffer_.end(),
            [](float value) { return value == 0.0F; });
    }
    void markAllObserved() {
        std::fill(occupancy_buffer_.begin(), occupancy_buffer_.end(), 0.75F);
    }
    float valueAt(const Vec3i& index) const {
        return occupancy_buffer_[getHashIndexFromGlobalIndex(index)];
    }
    map_data::RayCaster& raycaster() { return raycast_data_.raycaster; }
    Vec3i originIndex() const { return local_map_origin_i_; }
    void clearMap() { resetLocalMap(); }
    bool hasOccupiedCell() const {
        return std::any_of(occupancy_buffer_.begin(), occupancy_buffer_.end(),
            [this](float value) { return isOccupied(value); });
    }
    Vec3i sizeCells() const { return SlidMap_Config.map_size_i; }
    Vec3f sizeMeters() const {
        return SlidMap_Config.map_size_i.cast<double>() * SlidMap_Config.resolution;
    }
};

struct ParameterNode {
    std::unordered_map<std::string, rclcpp::ParameterValue> values;

    bool has_parameter(const std::string& name) const { return values.count(name) != 0; }
    void declare_parameter(const std::string& name, const rclcpp::ParameterValue& value) {
        values.emplace(name, value);
    }
    template <typename T> bool get_parameter(const std::string& name, T& value) const {
        const auto it = values.find(name);
        if (it == values.end()) return false;
        value = it->second.get<T>();
        return true;
    }
    rclcpp::Logger get_logger() const { return rclcpp::get_logger("metric_config_test"); }
};

LocalMapConfig::Config raycastConfig() {
    auto node = std::make_shared<ParameterNode>();
    node->values["local_map.resolution"] = rclcpp::ParameterValue(0.25);
    node->values["local_map.map_size"] =
        rclcpp::ParameterValue(std::vector<double>{10.0, 10.0, 6.0});
    node->values["local_map.point_filt_num"] = rclcpp::ParameterValue(1);
    node->values["local_map.raycasting.num_threads"] = rclcpp::ParameterValue(2);
    node->values["local_map.raycasting.ray_range"] =
        rclcpp::ParameterValue(std::vector<double>{0.25, 4.0});
    node->values["local_map.map_sliding.threshold"] = rclcpp::ParameterValue(1.0);
    node->values["local_map.virtual_ground_height"] = rclcpp::ParameterValue(-1.0);
    node->values["local_map.virtual_ceil_height"] = rclcpp::ParameterValue(1.0);
    LocalMapConfig::Config config;
    config.loadFromRosNode(node, "local_map");
    return config;
}

PointCloud cloudWithPoint(const Vec3f& position) {
    PclPoint point;
    point.x = static_cast<float>(position.x());
    point.y = static_cast<float>(position.y());
    point.z = static_cast<float>(position.z());
    point.intensity = 1.0F;
    PointCloud cloud;
    cloud.push_back(point);
    return cloud;
}

TEST(ProbMap, InitializesUnknownStorageAndRaycasterAtMapResolution) {
    ProbMapProbe map(Vec3f(1.0, 0.5, 0.5), 0.25);
    EXPECT_EQ(map.cellCount(), 45U);
    EXPECT_TRUE(map.allUnknown());

    auto& ray = map.raycaster();
    ASSERT_TRUE(ray.setInput(Vec3f(0.01, 0.01, 0.01), Vec3f(0.51, 0.01, 0.01)));
    Vec3f point;
    ASSERT_TRUE(ray.step(point));
    EXPECT_TRUE(point.isApprox(Vec3f(0.125, 0.125, 0.125)));
    ASSERT_TRUE(ray.step(point));
    EXPECT_TRUE(point.isApprox(Vec3f(0.375, 0.125, 0.125)));
    EXPECT_FALSE(ray.step(point));
}

TEST(ProbMap, SlidingPreservesOverlapAndClearsReusedCells) {
    ProbMapProbe map(Vec3f(2.0, 2.0, 0.0), 1.0);
    map.markAllObserved();
    map.mapSliding(Vec3f(1.1, -1.1, 0.1));

    for (int x = 0; x <= 2; ++x) {
        for (int y = -3; y <= -1; ++y) {
            const Vec3i index(x, y, 0);
            ASSERT_TRUE(map.insideLocalMap(index));
            const bool overlap = x <= 1 && y == -1;
            EXPECT_FLOAT_EQ(map.valueAt(index), overlap ? 0.75F : 0.0F);
        }
    }
}

TEST(ProbMap, NonOverlappingSlideClearsAllOccupancy) {
    ProbMapProbe map(Vec3f(2.0, 2.0, 0.0), 1.0);
    map.markAllObserved();
    map.mapSliding(Vec3f(4.1, 0.1, 0.1));
    EXPECT_TRUE(map.allUnknown());
    EXPECT_TRUE(map.insideLocalMap(Vec3i(4, 0, 0)));
}

TEST(ProbMap, LoadsRogMapDefaultsAndConvertsMetersBeforeInitializingStorage) {
    auto node = std::make_shared<ParameterNode>();
    LocalMapConfig::Config config;
    config.loadFromRosNode(node, "local_map");
    EXPECT_DOUBLE_EQ(config.resolution, 0.1);
    EXPECT_DOUBLE_EQ(config.map_sliding_thresh, -1.0);
    EXPECT_TRUE((config.half_map_size_i.array() == Vec3i(50, 50, 0).array()).all());
    EXPECT_TRUE(config.map_size_d.isApprox(Vec3f(10.1, 10.1, 0.1)));
    EXPECT_TRUE(config.half_map_size_d.isApprox(Vec3f(5.05, 5.05, 0.05)));

    ProbMapProbe map(config);
    EXPECT_TRUE((map.sizeCells().array() == Vec3i(101, 101, 1).array()).all());
    EXPECT_TRUE(map.sizeMeters().isApprox(config.map_size_d));
    EXPECT_EQ(map.cellCount(), 10201U);
    EXPECT_TRUE(map.allUnknown());
}

TEST(ProbMap, UsesLoadedMeterOverridesForGeometryAndBufferSize) {
    auto node = std::make_shared<ParameterNode>();
    node->values["local_map.resolution"] = rclcpp::ParameterValue(0.25);
    node->values["local_map.map_size"] =
        rclcpp::ParameterValue(std::vector<double>{1.0, 0.5, 0.0});
    node->values["local_map.fix_map_origin"] =
        rclcpp::ParameterValue(std::vector<double>{-1.0, 2.0, 0.0});
    LocalMapConfig::Config config;
    config.loadFromRosNode(node, "local_map");

    ProbMapProbe map(config);
    EXPECT_TRUE((map.sizeCells().array() == Vec3i(5, 3, 1).array()).all());
    EXPECT_EQ(map.cellCount(), 15U);
    EXPECT_TRUE(map.insideLocalMap(Vec3i(-4, 8, 0)));
}

TEST(ProbMap, HistoricalMeterOverridesRetainTheirOriginalGeometry) {
    auto node = std::make_shared<ParameterNode>();
    node->values["local_map.resolution"] = rclcpp::ParameterValue(0.05);
    node->values["local_map.map_sliding.threshold"] = rclcpp::ParameterValue(0.2);
    node->values["local_map.map_size"] =
        rclcpp::ParameterValue(std::vector<double>{10.0, 10.0, 2.5});
    LocalMapConfig::Config config;
    config.loadFromRosNode(node, "local_map");
    EXPECT_DOUBLE_EQ(config.map_sliding_thresh, 0.2);
    EXPECT_TRUE((config.half_map_size_i.array() == Vec3i(100, 100, 25).array()).all());

    ProbMapProbe map(config);
    EXPECT_TRUE((map.sizeCells().array() == Vec3i(201, 201, 51).array()).all());
    EXPECT_TRUE(map.sizeMeters().isApprox(Vec3f(10.05, 10.05, 2.55)));
    EXPECT_EQ(map.cellCount(), 2060451U);
}

TEST(ProbMap, ConfigConvertsFractionalMeterDimensionsAndRejectsInvalidSizes) {
    LocalMapConfig::Config config;
    config.resolution = 0.2;
    config.map_size_d = Vec3f(1.1, 0.6, 0.0);
    config.resetMapSize();
    EXPECT_TRUE((config.half_map_size_i.array() == Vec3i(2, 1, 0).array()).all());
    EXPECT_TRUE(config.map_size_d.isApprox(Vec3f(1.0, 0.6, 0.2)));
    ProbMapProbe map(config);
    EXPECT_EQ(map.cellCount(), 15U);

    config.resolution = 0.0;
    EXPECT_THROW(config.resetMapSize(), std::invalid_argument);
    config.resolution = 1.0;
    config.map_size_d = Vec3f(-1.0, 1.0, 1.0);
    EXPECT_THROW(config.resetMapSize(), std::invalid_argument);
    config.map_size_d = Vec3f(std::numeric_limits<double>::quiet_NaN(), 1.0, 1.0);
    EXPECT_THROW(config.resetMapSize(), std::invalid_argument);
    config.map_size_d = Vec3f(std::numeric_limits<double>::max(), 1.0, 1.0);
    EXPECT_THROW(config.resetMapSize(), std::overflow_error);
}

TEST(ProbMap, UpdatesRealEndpointAndFreesRayInterior) {
    const auto config = raycastConfig();
    ProbMapProbe map(config);
    const Vec3f sensor(0.125, 0.125, 0.125);
    map.updateProbMap(cloudWithPoint(Vec3f(1.625, 0.125, 0.125)), sensor, sensor);
    EXPECT_FLOAT_EQ(map.valueAt(Vec3i(6, 0, 0)), config.l_hit);
    EXPECT_LT(map.valueAt(Vec3i(2, 0, 0)), 0.0F);
}

TEST(ProbMap, ClippedFarEndpointDoesNotBecomeOccupied) {
    auto config = raycastConfig();
    config.raycast_range_max = 1.0;
    config.sqr_raycast_range_max = 1.0;
    ProbMapProbe map(config);
    const Vec3f sensor(0.125, 0.125, 0.125);
    EXPECT_TRUE(map.updateProbMap(cloudWithPoint(Vec3f(2.125, 0.125, 0.125)), sensor, sensor));
    EXPECT_FLOAT_EQ(map.valueAt(Vec3i(8, 0, 0)), 0.0F);
    EXPECT_LT(map.valueAt(Vec3i(2, 0, 0)), 0.0F);
    EXPECT_FALSE(map.hasOccupiedCell());
}

TEST(ProbMap, ClippedHeightEndpointsDoNotBecomeOccupied) {
    for (const double height : {-1.625, 1.625}) {
        ProbMapProbe map(raycastConfig());
        const Vec3f sensor(0.125, 0.125, 0.125);
        map.updateProbMap(cloudWithPoint(Vec3f(1.625, 0.125, height)), sensor, sensor);
        EXPECT_FALSE(map.allUnknown());
        EXPECT_FALSE(map.hasOccupiedCell()) << "height=" << height;
    }
}

TEST(ProbMap, ClippedMapEndpointDoesNotAliasAnOccupiedCell) {
    auto config = raycastConfig();
    config.map_size_d = Vec3f(2.0, 2.0, 2.0);
    config.resetMapSize();
    ProbMapProbe map(config);
    const Vec3f sensor(0.125, 0.125, 0.125);
    map.updateProbMap(cloudWithPoint(Vec3f(3.125, 0.125, 0.125)), sensor, sensor);
    EXPECT_FALSE(map.allUnknown());
    EXPECT_FALSE(map.hasOccupiedCell());
}

TEST(ProbMap, KeepsRealHitsInTheOuterHalfOfBoundaryCells) {
    auto config = raycastConfig();
    config.map_size_d = Vec3f(2.0, 2.0, 2.0);
    config.resetMapSize();
    ProbMapProbe map(config);
    const Vec3f sensor(0.125, 0.125, 0.125);
    map.updateProbMap(cloudWithPoint(Vec3f(1.1875, 0.125, 0.125)), sensor, sensor);
    EXPECT_FLOAT_EQ(map.valueAt(Vec3i(4, 0, 0)), config.l_hit);
}

TEST(ProbMap, FirstObservationAlignsEvenBelowSlidingThreshold) {
    auto config = raycastConfig();
    config.map_sliding_thresh = 100.0;
    ProbMapProbe map(config);
    const Vec3f sensor(0.875, 0.125, 0.125);
    map.updateProbMap(cloudWithPoint(Vec3f(2.375, 0.125, 0.125)), sensor, sensor);
    EXPECT_TRUE((map.originIndex().array() == Vec3i(3, 0, 0).array()).all());
    EXPECT_TRUE(map.hasOccupiedCell());
}

TEST(ProbMap, SlidesOnlyAboveThresholdAfterTheFirstObservation) {
    ProbMapProbe map(raycastConfig());
    for (const double x : {0.125, 0.625, 1.375}) {
        const Vec3f sensor(x, 0.125, 0.125);
        map.updateProbMap(cloudWithPoint(Vec3f(x + 1.5, 0.125, 0.125)), sensor, sensor);
        const int expected_x = x < 1.0 ? 0 : 5;
        EXPECT_TRUE((map.originIndex().array() == Vec3i(expected_x, 0, 0).array()).all());
    }
}

TEST(ProbMap, OutsideCenterSlidesAndSkipsThatFrameRegardlessOfThreshold) {
    auto config = raycastConfig();
    config.map_size_d = Vec3f(2.0, 2.0, 2.0);
    config.map_sliding_thresh = 100.0;
    config.resetMapSize();
    ProbMapProbe map(config);
    const Vec3f first_sensor(0.125, 0.125, 0.125);
    map.updateProbMap(cloudWithPoint(Vec3f(0.625, 0.125, 0.125)), first_sensor, first_sensor);
    ASSERT_TRUE(map.hasOccupiedCell());

    const Vec3f sensor(4.125, 0.125, 0.125);
    const auto cloud = cloudWithPoint(Vec3f(4.625, 0.125, 0.125));
    EXPECT_FALSE(map.updateProbMap(cloud, sensor, sensor));
    ASSERT_TRUE(map.insideLocalMap(sensor));
    EXPECT_TRUE((map.originIndex().array() == Vec3i(16, 0, 0).array()).all());
    EXPECT_TRUE(map.allUnknown());

    EXPECT_TRUE(map.updateProbMap(cloud, sensor, sensor));
    EXPECT_FLOAT_EQ(map.valueAt(Vec3i(18, 0, 0)), config.l_hit);
}

TEST(ProbMap, NegativeThresholdDoesNotDisableSliding) {
    auto config = raycastConfig();
    config.map_sliding_thresh = -1.0;
    ProbMapProbe map(config);
    for (const double x : {0.125, 0.625}) {
        const Vec3f sensor(x, 0.125, 0.125);
        map.updateProbMap(cloudWithPoint(Vec3f(x + 1.5, 0.125, 0.125)), sensor, sensor);
    }
    EXPECT_TRUE((map.originIndex().array() == Vec3i(2, 0, 0).array()).all());
}

TEST(ProbMap, ClearingMapRestoresFirstObservationAlignment) {
    auto config = raycastConfig();
    config.map_sliding_thresh = 100.0;
    ProbMapProbe map(config);
    const Vec3f first_sensor(0.125, 0.125, 0.125);
    map.updateProbMap(cloudWithPoint(Vec3f(1.625, 0.125, 0.125)), first_sensor, first_sensor);
    ASSERT_TRUE(map.hasOccupiedCell());
    map.clearMap();
    ASSERT_TRUE(map.allUnknown());

    const Vec3f sensor(0.875, 0.125, 0.125);
    map.updateProbMap(cloudWithPoint(Vec3f(2.375, 0.125, 0.125)), sensor, sensor);
    EXPECT_TRUE((map.originIndex().array() == Vec3i(3, 0, 0).array()).all());
    EXPECT_TRUE(map.hasOccupiedCell());
}

} // namespace
