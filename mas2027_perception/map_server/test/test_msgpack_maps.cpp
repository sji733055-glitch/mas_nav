#include "map_server_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <vector>
#include <unistd.h>

#include <gtest/gtest.h>
#include <msgpack.hpp>
#include <pcl_conversions/pcl_conversions.h>

namespace {
class MsgpackMap : public testing::Test {
protected:
    void SetUp() override {
        char pattern[] = "/tmp/map-server-msgpack-XXXXXX";
        const int descriptor = mkstemp(pattern);
        ASSERT_GE(descriptor, 0);
        close(descriptor);
        path = pattern;
    }

    void TearDown() override {
        std::remove(path.c_str());
    }

    void write(double origin_x = 0.0, double origin_y = 0.0, double origin_theta = 0.0,
        const std::vector<int>& terrain = {2, 0, 0, 0, 1, 0, 0, 0, 0},
        bool include_theta = true) {
        msgpack::sbuffer buffer;
        msgpack::packer<msgpack::sbuffer> pack(buffer);
        pack.pack_map(include_theta ? 7 : 6);
        pack.pack("width");
        pack.pack(3);
        pack.pack("height");
        pack.pack(3);
        pack.pack("resolution");
        pack.pack(0.1);
        pack.pack("origin_x");
        pack.pack(origin_x);
        pack.pack("origin_y");
        pack.pack(origin_y);
        if (include_theta) {
            pack.pack("origin_theta");
            pack.pack(origin_theta);
        }
        pack.pack("terrain");
        pack.pack(terrain);
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        file.write(buffer.data(), buffer.size());
    }

    rclcpp::NodeOptions node_options(const std::shared_ptr<rclcpp::Context>& context) const {
        const std::string topic = "/map_server_lifetime_test_" + std::to_string(getpid());
        rclcpp::NodeOptions options;
        options.context(context);
        options.parameter_overrides({
            rclcpp::Parameter("global_map.nav_map_path", path),
            rclcpp::Parameter("global_map.frame_id", "prior_map"),
            rclcpp::Parameter("global_map.map_pub_topic", topic + "/global_map"),
        });
        return options;
    }

    std::string path;
};

TEST_F(MsgpackMap, ConstructionBuildsGeometryOccupancyAndEsdfWithoutDirectionData) {
    write(-5.2370148, -7.8741794);
    const map_data::GlobalMap map(path);
    EXPECT_EQ(map.grid().width(), 3);
    EXPECT_EQ(map.grid().height(), 3);
    EXPECT_DOUBLE_EQ(map.grid().resolution(), 0.1);
    EXPECT_DOUBLE_EQ(map.grid().originX(), -5.2370148);
    EXPECT_DOUBLE_EQ(map.grid().originY(), -7.8741794);
    ASSERT_EQ(map.occupancy().size(), 9U);
    EXPECT_EQ(map.occupancy()[4], 100);
    EXPECT_EQ(std::count(map.occupancy().begin(), map.occupancy().end(), 0), 8);
    EXPECT_TRUE(map.esdf().geometry().matches(map.grid()));
    const auto distances = map.esdf().distances();
    ASSERT_EQ(distances.size(), 9U);
    EXPECT_DOUBLE_EQ(distances[4], -0.1);
    EXPECT_DOUBLE_EQ(distances[1], 0.1);
    EXPECT_NEAR(distances[0], std::sqrt(2.0) * 0.1, 1e-12);
}

TEST_F(MsgpackMap, OriginThetaIsRequired) {
    write(0.0, 0.0, 0.0, {2, 0, 0, 0, 1, 0, 0, 0, 0}, false);
    EXPECT_THROW((void)map_data::GlobalMap(path), std::runtime_error);
}

TEST_F(MsgpackMap, UnsupportedTerrainLabelsAreRejected) {
    for (int label : {4, 5, 6, 7, 255}) {
        write(0.0, 0.0, 0.0, {label, 0, 0, 0, 1, 0, 0, 0, 0});
        EXPECT_THROW((void)map_data::GlobalMap(path), std::runtime_error);
    }
}

TEST_F(MsgpackMap, ConsecutiveTerrainLabelsAreAccepted) {
    for (int label : {0, 1, 2, 3}) {
        write(0.0, 0.0, 0.0, {label, 0, 0, 0, 1, 0, 0, 0, 0});
        const map_data::GlobalMap map(path);
        EXPECT_EQ(map.occupancy()[0], label == 1 ? 100 : 0);
    }
}

TEST_F(MsgpackMap, IncompleteTerrainArraysAreRejected) {
    write(0.0, 0.0, 0.0, std::vector<int>(8));
    EXPECT_THROW((void)map_data::GlobalMap(path), std::runtime_error);
}

TEST_F(MsgpackMap, NonfiniteOriginsAreRejected) {
    for (const double value : {std::numeric_limits<double>::quiet_NaN(),
             std::numeric_limits<double>::infinity()}) {
        write(value, 0.0);
        EXPECT_THROW((void)map_data::GlobalMap(path), std::invalid_argument);
        write(0.0, value);
        EXPECT_THROW((void)map_data::GlobalMap(path), std::invalid_argument);
    }
}

TEST_F(MsgpackMap, NonzeroOrNonfiniteYawIsRejected) {
    for (const double theta : {0.1, std::numeric_limits<double>::quiet_NaN(),
             std::numeric_limits<double>::infinity()}) {
        write(0.0, 0.0, theta);
        EXPECT_THROW((void)map_data::GlobalMap(path), std::runtime_error);
    }
}

TEST_F(MsgpackMap, MissingOrEmptyFilesAreRejected) {
    EXPECT_THROW((void)map_data::GlobalMap(path), std::runtime_error);
    ASSERT_EQ(std::remove(path.c_str()), 0);
    EXPECT_THROW((void)map_data::GlobalMap(path), std::runtime_error);
}

TEST_F(MsgpackMap, GlobalMapIsRetainedForLateSubscribersWithoutPeriodicRepublishing) {
    using namespace std::chrono_literals;
    write(-2.0, 3.0);
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    auto server = std::make_shared<map_server::MapServerNode>(node_options(context));
    EXPECT_FALSE(server->has_parameter("global_map.pub_freq"));
    EXPECT_FALSE(server->has_parameter("global_map.direction_map_pub_topic"));
    const std::weak_ptr<map_server::MapServerNode> lifetime = server;
    rclcpp::NodeOptions observer_options;
    observer_options.context(context);
    auto observer = std::make_shared<rclcpp::Node>("static_map_observer", observer_options);
    std::vector<map_server::msg::GridMap> maps;
    const std::string topic = "/map_server_lifetime_test_" + std::to_string(getpid());
    const auto subscribe = [&] {
        return observer->create_subscription<map_server::msg::GridMap>(
            topic + "/global_map", rclcpp::QoS(1).reliable().transient_local(),
            [&](map_server::msg::GridMap::ConstSharedPtr map) { maps.push_back(*map); });
    };
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    rclcpp::executors::SingleThreadedExecutor executor(executor_options);
    executor.add_node(server);
    executor.add_node(observer);
    const auto wait_for_map = [&](std::chrono::milliseconds timeout) {
        const auto count = maps.size();
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (maps.size() == count && std::chrono::steady_clock::now() < deadline) {
            executor.spin_once(10ms);
        }
        return maps.size() > count;
    };

    // 首次订阅和重新订阅都发生在构造函数发布之后。
    auto map_sub = subscribe();
    ASSERT_TRUE(wait_for_map(3s));
    EXPECT_FALSE(wait_for_map(1200ms)); // 覆盖原先的 1 Hz 重发周期。
    map_sub.reset();
    map_sub = subscribe();
    ASSERT_TRUE(wait_for_map(3s));
    ASSERT_EQ(maps.size(), 2U);
    EXPECT_EQ(maps[0], maps[1]);
    const auto& first = maps.front();
    EXPECT_EQ(first.header.frame_id, "prior_map");
    EXPECT_EQ(first.width, 3U);
    EXPECT_EQ(first.height, 3U);
    EXPECT_DOUBLE_EQ(first.resolution, 0.1);
    EXPECT_DOUBLE_EQ(first.origin_x, -2.0);
    EXPECT_DOUBLE_EQ(first.origin_y, 3.0);
    EXPECT_DOUBLE_EQ(first.origin_theta, 0.0);
    EXPECT_EQ(first.revision, 1U);
    ASSERT_EQ(first.occupancy.size(), 9U);
    EXPECT_EQ(first.occupancy[4], 100);
    EXPECT_EQ(std::count(first.occupancy.begin(), first.occupancy.end(), 0), 8);
    ASSERT_EQ(first.esdf_m.size(), 9U);
    EXPECT_DOUBLE_EQ(first.esdf_m[4], -0.1);
    ASSERT_EQ(first.terrain_labels.size(), 9U);
    EXPECT_EQ(first.terrain_labels[0], map_server::msg::GridMap::TERRAIN_SLOPE);

    executor.remove_node(server);
    executor.remove_node(observer);
    server.reset();
    EXPECT_TRUE(lifetime.expired());
    map_sub.reset();
    observer.reset();
    context->shutdown("static map test complete");
}

TEST_F(MsgpackMap, OnlyValidObservationsAdvanceLocalMapStampAndRevision) {
    using namespace std::chrono_literals;
    write();
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    auto options = node_options(context);
    const std::string topic = "/local_map_test_" + std::to_string(getpid());
    options.append_parameter_override("local_map.odom_topic", topic + "/odom");
    options.append_parameter_override("local_map.cloud_topic", topic + "/cloud");
    options.append_parameter_override("local_map.map_pub_topic", topic + "/map");
    auto server = std::make_shared<map_server::MapServerNode>(options);
    auto observer = std::make_shared<rclcpp::Node>(
        "local_map_observer", rclcpp::NodeOptions().context(context));
    auto odom_pub = observer->create_publisher<nav_msgs::msg::Odometry>(topic + "/odom", 1);
    auto cloud_pub = observer->create_publisher<sensor_msgs::msg::PointCloud2>(topic + "/cloud", 1);
    std::vector<map_server::msg::GridMap> maps;
    auto sub = observer->create_subscription<map_server::msg::GridMap>(
        topic + "/map", 10,
        [&](map_server::msg::GridMap::ConstSharedPtr map) { maps.push_back(*map); });
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    rclcpp::executors::SingleThreadedExecutor executor(executor_options);
    executor.add_node(server);
    executor.add_node(observer);
    const auto spin_until = [&](auto ready) {
        const auto deadline = std::chrono::steady_clock::now() + 3s;
        while (!ready() && std::chrono::steady_clock::now() < deadline) {
            executor.spin_once(10ms);
        }
        return ready();
    };
    ASSERT_TRUE(spin_until([&] {
        return odom_pub->get_subscription_count() && cloud_pub->get_subscription_count() &&
               sub->get_publisher_count();
    }));

    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "odom";
    odom.header.stamp.sec = 1;
    odom.child_frame_id = "base_link";
    odom.pose.pose.orientation.w = 1.0;
    const auto send_cloud = [&](uint32_t ns, float x) {
        PointCloud cloud;
        cloud.push_back(PclPoint(x, 0.0F, 0.0F, 0.0F));
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(cloud, msg);
        msg.header = odom.header;
        msg.header.stamp.nanosec = ns;
        cloud_pub->publish(msg);
    };
    const auto drain_callbacks = [&] {
        const auto deadline = std::chrono::steady_clock::now() + 100ms;
        while (std::chrono::steady_clock::now() < deadline) {
            executor.spin_once(10ms);
        }
    };
    // 三个时间戳都在同一条里程计的匹配范围内。
    odom_pub->publish(odom);
    drain_callbacks();
    send_cloud(0, 1.0F);
    ASSERT_TRUE(spin_until([&] { return !maps.empty(); }));
    send_cloud(5'000'000, 0.01F); // 小于最小射线距离，整帧被过滤。
    drain_callbacks();
    ASSERT_EQ(maps.size(), 1U);
    send_cloud(10'000'000, 1.0F);
    ASSERT_TRUE(spin_until([&] { return maps.size() >= 2; }));
    EXPECT_EQ(maps[0].header.stamp, odom.header.stamp);
    EXPECT_EQ(maps[0].revision, 1U);
    EXPECT_EQ(maps[1].header.stamp.nanosec, 10'000'000U);
    EXPECT_EQ(maps[1].revision, 2U);
    EXPECT_EQ(maps[1].occupancy, maps[0].occupancy);

    // 等于 20 ms 时应匹配，超出 1 ns 时不能放宽。两个绝对时间先转为 double
    // 再相减会把 1.020 s 和 1.000 s 的差误判为大于 0.020 s。
    send_cloud(20'000'000, 1.0F);
    ASSERT_TRUE(spin_until([&] { return maps.size() == 3; }));
    EXPECT_EQ(maps.back().header.stamp.nanosec, 20'000'000U);
    EXPECT_EQ(maps.back().revision, 3U);
    send_cloud(20'000'001, 1.0F);
    drain_callbacks();
    EXPECT_EQ(maps.size(), 3U);

    // 在实际 ROS 时间量级下，连续两个不同纳秒不可被当作相同观测。
    odom.header.stamp.sec = 1'700'000'000;
    odom_pub->publish(odom);
    drain_callbacks();
    send_cloud(0, 1.0F);
    ASSERT_TRUE(spin_until([&] { return maps.size() == 4; }));
    send_cloud(1, 1.0F);
    ASSERT_TRUE(spin_until([&] { return maps.size() == 5; }));
    EXPECT_EQ(maps.back().header.stamp.nanosec, 1U);
    EXPECT_EQ(maps.back().revision, 5U);
    send_cloud(1, 1.0F);
    drain_callbacks();
    EXPECT_EQ(maps.size(), 5U);
    context->shutdown("local map publication test complete");
}

} // namespace
