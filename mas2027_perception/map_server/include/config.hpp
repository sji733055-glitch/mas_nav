#pragma once
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include "map_data/math.hpp"

typedef pcl::PointXYZI PclPoint;
typedef pcl::PointCloud<PclPoint> PointCloud;

namespace GlobalMapConfig {

class Config {
public:
    template <typename NodeT> void loadFromRosNode(const NodeT& node, const std::string& prefix) {
        auto load = [&node, &prefix](const std::string& key, auto& value) {
            const std::string param_name = prefix + "." + key;
            if (!node->has_parameter(param_name)) {
                node->declare_parameter(param_name, rclcpp::ParameterValue(value));
            }
            if (!node->get_parameter(param_name, value)) {
                RCLCPP_WARN(node->get_logger(),
                    "[GlobalMapConfig] parameter '%s' not found after declaration, using default.",
                    param_name.c_str());
            }
        };

        nav_map_path.clear();
        load("nav_map_path", nav_map_path);
        frame_id = "map";
        load("frame_id", frame_id);
        map_pub_topic = "/global_map";
        load("map_pub_topic", map_pub_topic);

        if (nav_map_path.empty() || frame_id.empty()) {
            throw std::invalid_argument(
                prefix + ".nav_map_path and " + prefix + ".frame_id must be nonempty");
        }
    }

    // 相对路径以 map_server 的安装 share 目录为基准，由节点解析。
    std::string nav_map_path;
    std::string frame_id;
    std::string map_pub_topic;
};

}

namespace LocalMapConfig {

class Config {
public:
    Config() = default;
    // 从 ROS2 参数服务器加载配置
    template <typename NodeT> void loadFromRosNode(const NodeT& node, const std::string& prefix) {
        //载入单值参数
        auto load = [&node, &prefix](const std::string& key, auto& value) {
            const std::string param_name = prefix + "." + key;
            if (!node->has_parameter(param_name)) {
                node->declare_parameter(param_name, rclcpp::ParameterValue(value));
            }
            if (!node->get_parameter(param_name, value)) {
                RCLCPP_WARN(node->get_logger(),
                    "[LocalMapConfig] parameter '%s' not found after declaration, using default.",
                    param_name.c_str());
            }
        };
        //载入三维向量参数
        auto loadVec3 = [&node, &prefix](
                            const std::string& key, const std::vector<double>& default_value) {
            std::vector<double> values = default_value;
            const std::string param_name = prefix + "." + key;
            if (!node->has_parameter(param_name)) {
                node->declare_parameter(param_name, rclcpp::ParameterValue(values));
            }
            if (!node->get_parameter(param_name, values)) {
                RCLCPP_WARN(node->get_logger(),
                    "[LocalMapConfig] parameter '%s' not found after declaration, using default vector.",
                    param_name.c_str());
            }
            if (values.size() != 3) {
                throw std::invalid_argument(param_name + " size is not 3!");
            }
            return map_data::Vec3f(values[0], values[1], values[2]);
        };
        //载入二维向量参数
        auto loadVec2 = [&node, &prefix](
                            const std::string& key, const std::vector<double>& default_value) {
            std::vector<double> values = default_value;
            const std::string param_name = prefix + "." + key;
            if (!node->has_parameter(param_name)) {
                node->declare_parameter(param_name, rclcpp::ParameterValue(values));
            }
            if (!node->get_parameter(param_name, values)) {
                RCLCPP_WARN(node->get_logger(),
                    "[LocalMapConfig] parameter '%s' not found after declaration, using default vector.",
                    param_name.c_str());
            }
            if (values.size() != 2) {
                throw std::invalid_argument(param_name + " size is not 2!");
            }
            return values;
        };
        cloud_topic = "/cloud_registered_full";
        load("cloud_topic", cloud_topic);

        odom_topic = "/Odometry";
        load("odom_topic", odom_topic);

        map_pub_topic = "/local_map";
        load("map_pub_topic", map_pub_topic);

        frame_id = "odom";
        load("frame_id", frame_id);

        base_frame = "base_link";
        load("base_frame", base_frame);

        odom_buffer_size = 200;
        load("odom_buffer_size", odom_buffer_size);

        odom_max_time_diff_s = 0.02;
        load("odom_max_time_diff_s", odom_max_time_diff_s);

        sensor_offset = loadVec3("sensor_offset", {0.0, 0.0, 0.0});

        if (cloud_topic.empty() || odom_topic.empty() || map_pub_topic.empty() ||
            frame_id.empty() || base_frame.empty()) {
            throw std::invalid_argument(prefix + " topics and frames must be nonempty");
        }
        if (odom_buffer_size < 1) {
            throw std::invalid_argument(prefix + ".odom_buffer_size must be positive");
        }
        if (!std::isfinite(odom_max_time_diff_s) || odom_max_time_diff_s <= 0.0) {
            throw std::invalid_argument(
                prefix + ".odom_max_time_diff_s must be finite and positive");
        }
        if (!sensor_offset.allFinite()) {
            throw std::invalid_argument(prefix + ".sensor_offset must contain finite coordinates");
        }

        map_sliding_thresh = -1.0;
        load("map_sliding.threshold", map_sliding_thresh);

        fix_map_origin = map_data::Vec3f(0.0, 0.0, 0.0);
        fix_map_origin = loadVec3("fix_map_origin", {0.0, 0.0, 0.0});

        resolution = 0.1;
        load("resolution", resolution);

        map_size_d = map_data::Vec3f(10.0, 10.0, 0.0);
        map_size_d = loadVec3("map_size", {10.0, 10.0, 0.0});

        projection = ProjectionConfig{};
        load("projection.z_min", projection.z_min);
        load("projection.z_max", projection.z_max);
        load("projection.min_observed_voxels", projection.min_observed_voxels);
        load("projection.surface_height_delta_max", projection.surface_height_delta_max);
        load("projection.wall_height_delta_min", projection.wall_height_delta_min);
        load("projection.wall_occupancy_ratio_min", projection.wall_occupancy_ratio_min);
        load("projection.tunnel_height_delta_min", projection.tunnel_height_delta_min);
        load("projection.tunnel_height_delta_max", projection.tunnel_height_delta_max);
        load("projection.tunnel_occupancy_ratio_max", projection.tunnel_occupancy_ratio_max);

        const auto valid_height = [](double value) { return std::isfinite(value) && value >= 0.0; };
        const auto valid_ratio = [](double value) { return value >= 0.0 && value <= 1.0; };
        if (!std::isfinite(projection.z_min) || !std::isfinite(projection.z_max) ||
            projection.z_min >= projection.z_max) {
            throw std::invalid_argument(
                prefix + ".projection height range must be finite and satisfy z_min < z_max");
        }
        if (projection.min_observed_voxels < 1) {
            throw std::invalid_argument(
                prefix + ".projection.min_observed_voxels must be positive");
        }
        if (!valid_height(projection.surface_height_delta_max) ||
            !valid_height(projection.wall_height_delta_min) ||
            !valid_height(projection.tunnel_height_delta_min) ||
            !valid_height(projection.tunnel_height_delta_max) ||
            projection.tunnel_height_delta_min > projection.tunnel_height_delta_max) {
            throw std::invalid_argument(
                prefix +
                ".projection heights must be finite and nonnegative, with tunnel min <= max");
        }
        if (!valid_ratio(projection.wall_occupancy_ratio_min) ||
            !valid_ratio(projection.tunnel_occupancy_ratio_max)) {
            throw std::invalid_argument(prefix + ".projection occupancy ratios must be in [0, 1]");
        }

        /*----raycast 参数加载部分----*/
        // 强度阈值不大于 0 时不进行强度过滤。
        intensity_thresh = -1;
        load("intensity_thresh", intensity_thresh);
        // 每 N 个点处理一个；至少为 1，避免抽样时对 0 取模。
        point_filt_num = 2;
        load("point_filt_num", point_filt_num);
        if (point_filt_num <= 0) {
            point_filt_num = 1;
        }

        raycast_num_threads = 4;
        load("raycasting.num_threads", raycast_num_threads);
        if (raycast_num_threads <= 0) {
            raycast_num_threads = 1;
        }

        // 射线范围单位为米；平方值供距离筛选使用，不单独作为 ROS 参数。
        const auto ray_range = loadVec2("raycasting.ray_range", {0.3, 10.0});
        raycast_range_min = ray_range[0];
        raycast_range_max = ray_range[1];
        if (!std::isfinite(raycast_range_min) || !std::isfinite(raycast_range_max) ||
            raycast_range_min < 0.0 || raycast_range_max <= raycast_range_min) {
            throw std::invalid_argument(
                prefix + ".raycasting.ray_range must be finite and satisfy 0 <= min < max");
        }
        sqr_raycast_range_min = raycast_range_min * raycast_range_min;
        sqr_raycast_range_max = raycast_range_max * raycast_range_max;
        if (!std::isfinite(sqr_raycast_range_min) || !std::isfinite(sqr_raycast_range_max)) {
            throw std::invalid_argument(
                prefix + ".raycasting.ray_range squared exceeds double range");
        }

        // 完整更新盒尺寸，单位为米；半窗口格数在 resetMapSize() 中计算。
        // 默认与 ROGMap 一致，实际更新范围由 updateLocalBox() 与滑窗取交集。
        local_update_box_d = loadVec3("raycasting.local_update_box", {999.0, 999.0, 999.0});

        virtual_ground_height = -0.80;
        virtual_ceil_height = 1.80;
        load("virtual_ground_height", virtual_ground_height);
        load("virtual_ceil_height", virtual_ceil_height);
        if (!std::isfinite(virtual_ground_height) || !std::isfinite(virtual_ceil_height) ||
            virtual_ground_height >= virtual_ceil_height) {
            throw std::invalid_argument(
                prefix + ".virtual heights must be finite and satisfy ground < ceil");
        }

        //击中一次增加的概率
        p_hit = 0.90f;
        load("probability.p_hit", p_hit);
        //未击中一次减少的概率
        p_miss = 0.45f;
        load("probability.p_miss", p_miss);
        //概率更新的最小值
        p_min = 0.12f;
        load("probability.p_min", p_min);
        //概率更新的最大值
        p_max = 0.97f;
        load("probability.p_max", p_max);
        //占据的概率阈值
        p_occ = 0.85f;
        load("probability.p_occ", p_occ);
        //空闲的概率阈值
        p_free = 0.50f;
        load("probability.p_free", p_free);
        //logit函数将概率值映射到对数几率空间，便于后续的概率更新计算,概率更新变为加法
        auto logit = [](float x) { return std::log(x / (1.0f - x)); };
        l_hit = logit(p_hit);
        l_miss = logit(p_miss);
        l_min = logit(p_min);
        l_max = logit(p_max);
        l_occ = logit(p_occ);
        l_free = logit(p_free);

        resetMapSize();
    }
    // 点云和里程计 pose 均位于 frame_id，里程计 child_frame_id 为 base_frame。
    std::string cloud_topic, odom_topic, frame_id, base_frame;
    std::string map_pub_topic;
    // 最大缓存样本数，以及点云与最近里程计的最大时间差（秒）。
    int odom_buffer_size{};
    double odom_max_time_diff_s{};

    // 雷达原点在 base_frame 中的位置（米）；实际安装值由 YAML 配置。
    map_data::Vec3f sensor_offset{map_data::Vec3f::Zero()};

    struct ProjectionConfig {
        // 投影扫描的地图坐标系高度范围，单位为米。
        double z_min{-0.25};
        double z_max{0.25};
        int min_observed_voxels{2};
        // 高度差以米为单位，占据比例取值为 [0, 1]。
        double surface_height_delta_max{0.10};
        double wall_height_delta_min{0.20};
        double wall_occupancy_ratio_min{0.80};
        double tunnel_height_delta_min{0.24};
        double tunnel_height_delta_max{0.40};
        double tunnel_occupancy_ratio_max{0.55};
    };

    double resolution{};
    double map_sliding_thresh{};
    map_data::Vec3f fix_map_origin{map_data::Vec3f::Zero()};
    map_data::Vec3f map_size_d{map_data::Vec3f::Zero()};
    map_data::Vec3f half_map_size_d{map_data::Vec3f::Zero()};
    map_data::Vec3i half_map_size_i{map_data::Vec3i::Zero()};

    ProjectionConfig projection;

    // 点云过滤及射线参数；距离为米，平方距离为平方米。
    int intensity_thresh{}, point_filt_num{}, raycast_num_threads{};
    double raycast_range_min{}, raycast_range_max{};
    double sqr_raycast_range_min{}, sqr_raycast_range_max{};

    // 更新盒的完整尺寸（米）和每轴半窗口格数，不是全局位置索引。
    map_data::Vec3f local_update_box_d{map_data::Vec3f::Zero()};
    map_data::Vec3i half_local_update_box_i{map_data::Vec3i::Zero()};

    // 下面是概率更新相关参数
    float p_hit{}, p_miss{}, p_min{}, p_max{}, p_occ{}, p_free{};
    float l_hit{}, l_miss{}, l_min{}, l_max{}, l_occ{}, l_free{};

    //虚拟高度范围，用于限制体素更新的高度范围，单位为米
    double virtual_ceil_height{}, virtual_ground_height{};

    void resetMapSize() {
        if (!std::isfinite(resolution) || resolution <= 0.0 || !std::isfinite(1.0 / resolution) ||
            !std::isfinite(map_sliding_thresh) || !fix_map_origin.allFinite() ||
            !map_size_d.allFinite() || (map_size_d.array() < 0.0).any()) {
            throw std::invalid_argument("invalid sliding map configuration");
        }
        if (!local_update_box_d.allFinite() || (local_update_box_d.array() < 0.0).any()) {
            throw std::invalid_argument(
                "local update box dimensions must be finite and nonnegative");
        }

        half_map_size_d = map_size_d / 2;
        const map_data::Vec3f half_size_in_cells = half_map_size_d / resolution;
        constexpr int max_half_size_i = (std::numeric_limits<int>::max() - 1) / 2;
        if (!half_size_in_cells.allFinite() ||
            (half_size_in_cells.array() > static_cast<double>(max_half_size_i)).any()) {
            throw std::overflow_error("sliding map axis cell count exceeds int range");
        }
        half_map_size_i = half_size_in_cells.cast<int>();

        // 与 ROGMap 一样，按奇数格数回算实际米制尺寸。
        map_size_d =
            (half_map_size_i * 2 + map_data::Vec3i::Constant(1)).cast<double>() * resolution;
        half_map_size_d = map_size_d / 2;
        if (!map_size_d.allFinite()) {
            throw std::overflow_error("aligned sliding map size exceeds coordinate range");
        }

        const map_data::Vec3f half_update_box_in_cells = local_update_box_d / 2.0 / resolution;
        if (!half_update_box_in_cells.allFinite() ||
            (half_update_box_in_cells.array() > static_cast<double>(max_half_size_i)).any()) {
            throw std::overflow_error("local update box axis cell count exceeds int range");
        }
        half_local_update_box_i = half_update_box_in_cells.cast<int>();
        // 与地图尺寸采用相同约定：每轴保留中心格，完整格数为 2 * half + 1。
        local_update_box_d =
            (half_local_update_box_i * 2 + map_data::Vec3i::Constant(1)).cast<double>() *
            resolution;
        if (!local_update_box_d.allFinite()) {
            throw std::overflow_error("aligned local update box exceeds coordinate range");
        }
    }
};

}
