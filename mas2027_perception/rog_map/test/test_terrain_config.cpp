#include <gtest/gtest.h>
#include <map>
#include <memory>
#include <rog_map/rog_map_core/config.hpp>
#include <yaml-cpp/yaml.h>

namespace {
// Exercise the actual ROS loader without creating DDS participants or hardware.
struct ParameterNode {
    std::map<std::string, rclcpp::ParameterValue> values;
    bool has_parameter(const std::string& key) const {
        return values.count(key) != 0;
    }
    void declare_parameter(const std::string& key, const rclcpp::ParameterValue& value) {
        values.emplace(key, value);
    }
    template <typename T> bool get_parameter(const std::string& key, T& value) const {
        const auto it = values.find(key);
        if (it == values.end())
            return false;
        value = it->second.get<T>();
        return true;
    }
    rclcpp::Logger get_logger() const {
        return rclcpp::get_logger("terrain_config_test");
    }
};

void loadYaml(const YAML::Node& yaml, const std::string& prefix, ParameterNode& node) {
    for (const auto& entry : yaml) {
        const auto key = prefix.empty() ? entry.first.as<std::string>()
                                        : prefix + "." + entry.first.as<std::string>();
        if (entry.second.IsMap()) {
            loadYaml(entry.second, key, node);
            continue;
        }
        if (entry.second.IsSequence()) {
            node.values[key] = rclcpp::ParameterValue(entry.second.as<std::vector<double>>());
            continue;
        }
        const auto text = entry.second.as<std::string>();
        if (text == "true" || text == "false") {
            node.values[key] = rclcpp::ParameterValue(entry.second.as<bool>());
        } else {
            try {
                node.values[key] = rclcpp::ParameterValue(entry.second.as<int>());
            } catch (const YAML::BadConversion&) {
                try {
                    node.values[key] = rclcpp::ParameterValue(entry.second.as<double>());
                } catch (const YAML::BadConversion&) {
                    node.values[key] = rclcpp::ParameterValue(text);
                }
            }
        }
    }
}

TEST(ProjectionConfigLoading, CurrentMapYamlAndTunnelOverridesReachConfiguration) {
    auto node = std::make_shared<ParameterNode>();
    const auto yaml = YAML::LoadFile(MAP_CONFIG_FILE);
    loadYaml(yaml["/**"]["ros__parameters"], "", *node);
    rog_map::Config config;
    EXPECT_NO_THROW(config.loadFromRosNode(node, "local_map.rog_map"));
    EXPECT_DOUBLE_EQ(config.surface_height_delta_max, .08);
    EXPECT_DOUBLE_EQ(config.tunnel_height_delta_min, .25);
    EXPECT_DOUBLE_EQ(config.tunnel_height_delta_max, .75);
    EXPECT_DOUBLE_EQ(config.tunnel_occupancy_ratio_max, .45);
    for (const auto& value : node->values)
        EXPECT_EQ(value.first.find("projection.terrain."), std::string::npos);
    node->values["local_map.rog_map.projection.tunnel_height_delta_max"] =
        rclcpp::ParameterValue(.6);
    node->values["local_map.rog_map.projection.tunnel_occupancy_ratio_max"] =
        rclcpp::ParameterValue(.3);
    config.loadFromRosNode(node, "local_map.rog_map");
    EXPECT_DOUBLE_EQ(config.tunnel_height_delta_max, .6);
    EXPECT_DOUBLE_EQ(config.tunnel_occupancy_ratio_max, .3);
    node->values["local_map.rog_map.projection.tunnel_occupancy_ratio_max"] =
        rclcpp::ParameterValue(1.1);
    EXPECT_THROW(config.loadFromRosNode(node, "local_map.rog_map"), std::invalid_argument);
}
} // namespace
