/**
 * This file is part of ROG-Map
 *
 * Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
 * Developed by Yunfan REN <renyf at connect dot hku dot hk>
 * for more information see <https://github.com/hku-mars/ROG-Map>.
 * If you use this code, please cite the respective publications as
 * listed on the above website.
 *
 * ROG-Map is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * ROG-Map is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * ROGMapROS —— ROGMap 的 ROS 2 适配层。
 *
 * 职责：把纯算法库 rog_map 挂到任意既有的 rclcpp / rclcpp_lifecycle 节点上（自己【不】持有节点，
 * 也不提供可执行文件），负责订阅、ROS 时钟与地图更新线程调度。
 * 导航链路上，它由 map_server::MapServerNode 在进程内构造；
 * rog_map_node 里的独立宿主只用于离线调试建图。
 *
 * 线程模型（建议按此顺序阅读本文件）：
 *   - odomCallback / cloudCallback：订阅回调，只做校验与数据搬运，不做地图计算，必须保持轻量；
 *   - updateWorkerLoop：唯一的后台工作线程，串行消费点云并调用 ROGMap::updateMapInternal()；
 *   - watchdogCallback：1 Hz 定时器，仅用于"收不到点云"告警；
 *
 * 关键约定：
 *   - 地图更新只在 updateWorkerLoop 里串行发生，外部（规划器）通过不可变快照读取，不加地图锁；
 */

#ifndef ROG_MAP_ROS_HPP
#define ROG_MAP_ROS_HPP

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/create_subscription.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <rog_map/rog_map.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#ifdef _OPENMP
#include <omp.h>
#endif

namespace rog_map {
using namespace super_utils;

class ROGMapROS : public ROGMap {
    /// 共享指针构造重载保留宿主强引用；借用 Node& 的成员版本不填充这两个指针。
    rclcpp::Node::SharedPtr nh_;
    rclcpp_lifecycle::LifecycleNode::SharedPtr lifecycle_nh_;
    /// 只借用宿主的 node interfaces，而不是整节点：这样本类既能挂在普通节点上，
    /// 也能挂在生命周期节点上，且不会与宿主的执行器产生所有权纠缠。
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_;
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics_;
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr node_timers_;
    rclcpp::node_interfaces::NodeClockInterface::SharedPtr node_clock_;
    rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr node_logging_;
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_parameters_;
    /// 覆写基类的纯虚时钟：ROGMap 内部所有时间戳统一取 ROS 时钟（可仿真时间），
    /// 而不是 std::chrono 的墙上时间。
    const double getSystemWalltimeNow() override {
        return now().seconds();
    }

    /// 上游遗留的 rclcpp::Time 版本重载，当前仓库内无调用点（保留以兼容上游接口）。
    void getSystemWalltimeNow(rclcpp::Time& _in) {
        _in = now();
    };

    rclcpp::Time now() const {
        return node_clock_->get_clock()->now();
    }

    /// 从宿主节点借用各类 node interface。模板化是为了同时接受
    /// rclcpp::Node::SharedPtr 与 rclcpp_lifecycle::LifecycleNode::SharedPtr。
    template <typename NodeT> void bindNode(NodeT node) {
        node_base_ = node->get_node_base_interface();
        node_topics_ = node->get_node_topics_interface();
        node_timers_ = node->get_node_timers_interface();
        node_clock_ = node->get_node_clock_interface();
        node_logging_ = node->get_node_logging_interface();
        node_parameters_ = node->get_node_parameters_interface();
    }

    rclcpp::CallbackGroup::SharedPtr createCallbackGroup(rclcpp::CallbackGroupType type) {
        return node_base_->create_callback_group(type);
    }

    template <typename MsgT, typename CallbackT>
    typename rclcpp::Subscription<MsgT>::SharedPtr createSubscription(const std::string& topic,
        const rclcpp::QoS& qos, CallbackT&& callback,
        const rclcpp::SubscriptionOptions& options = rclcpp::SubscriptionOptions()) {
        return rclcpp::create_subscription<MsgT>(
            node_parameters_, node_topics_, topic, qos, std::forward<CallbackT>(callback), options);
    }

    /// group 传 nullptr 时定时器落在默认回调组（节点默认是 MutuallyExclusive）。
    template <typename DurationRepT, typename DurationT, typename CallbackT>
    rclcpp::TimerBase::SharedPtr createWallTimer(
        std::chrono::duration<DurationRepT, DurationT> period, CallbackT&& callback,
        rclcpp::CallbackGroup::SharedPtr group = nullptr) {
        return rclcpp::create_wall_timer(
            period, std::forward<CallbackT>(callback), group, node_base_.get(), node_timers_.get());
    }

    /// 点云接力区：ROS 回调只把最新一帧放进这里，重活交给 updateWorkerLoop。
    /// 这样即使建图一帧耗时超过点云周期，订阅回调也不会阻塞执行器。
    struct ROSCallback {
        /// odom 与 cloud 各自独立互斥组，避免两者互相排队；update 组给看门狗定时器用。
        rclcpp::CallbackGroup::SharedPtr odom_me_cbk_group, cloud_me_cbk_group, update_cbk_group;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub;
        /// 自上次被工作线程取走后累积的帧数；>1 表示发生了丢帧（只保留最新帧，丢弃中间帧）。
        int unfinished_frame_cnt{0};
        /// 与 pc 配对的位姿，取的是「点云回调时刻」的最近 odom，而非点云自带时间戳。
        Pose pc_pose;
        /// Only the ROS callbacks access this input pose, under updete_lock.
        /// The base class robot_state_ belongs to the map update worker.
        Pose latest_odom_pose;
        double latest_odom_received_s{0.0};
        bool has_latest_odom{false};
        PointCloud pc;
        /// 点云回调时刻的 odom 年龄（毫秒），用于性能统计判断里程计是否滞后。
        double pc_odom_age_ms{0.0};
        rclcpp::TimerBase::SharedPtr update_timer;
        /// 注意：updete_lock 是上游的拼写（应为 update_lock），为兼容上游此处不改名。
        std::mutex updete_lock;
        std::condition_variable cv;
        /// 置位并 notify_all() 即可让工作线程退出（见 stopUpdateWorker）。
        std::atomic<bool> stop_worker{false};
        std::thread update_worker;
    } rc_;
    /// 串行化整次地图更新。当前只有更新线程获取；预留给后续外部地图读写（如离线保存/加载）接入。
    std::mutex map_io_mutex_;
    /// 里程计回调只更新供点云配对的输入位姿；地图状态由更新线程独占。
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg) {
        if (performance_monitor_) {
            performance_monitor_->recordOdom(now().seconds());
        }
        std::lock_guard<std::mutex> lk(rc_.updete_lock);
        rc_.latest_odom_pose =
            std::make_pair(Vec3f(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y,
                               odom_msg->pose.pose.position.z),
                Quatf(odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x,
                    odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z));
        rc_.latest_odom_received_s = now().seconds();
        rc_.has_latest_odom = true;
    }

    /// 点云回调：只做四件事——校验、转换、入槽、唤醒工作线程。
    /// 全程不触碰地图容器，唯一的重量级操作是 pcl::fromROSMsg（点云反序列化）。
    /// 采用 take-latest 语义：持续到来的点云会覆盖槽位，工作线程永远只处理最新一帧。
    void cloudCallback(sensor_msgs::msg::PointCloud2::UniquePtr cloud_msg) {
        const double cbk_t = now().seconds();
        const double msg_stamp = rclcpp::Time(cloud_msg->header.stamp).seconds();
        // 队列时延 = 回调时刻 - 消息时间戳；stamp 为 0（未打时间戳）时记为 0 不参与统计。
        const double queue_delay_ms =
            msg_stamp > 0.0 ? std::max(0.0, cbk_t - msg_stamp) * 1000.0 : 0.0;
        const double msg_points =
            static_cast<double>(cloud_msg->width) * static_cast<double>(cloud_msg->height);
        if (performance_monitor_) {
            performance_monitor_->recordCloudCallback(cbk_t, msg_points, queue_delay_ms, 0.0);
        }
        // 丢弃原因都会被性能监视器分类计数，便于区分「没数据」和「数据被主动丢掉」。
        if (msg_points <= 0.0) {
            if (performance_monitor_) {
                performance_monitor_->recordCloudDropEmpty();
            }
            return;
        }
        // Copy one consistent odom sample before the potentially slow conversion.
        Pose paired_pose;
        double paired_odom_received_s = 0.0;
        bool has_paired_odom = false;
        {
            std::lock_guard<std::mutex> lk(rc_.updete_lock);
            has_paired_odom = rc_.has_latest_odom;
            if (has_paired_odom) {
                paired_pose = rc_.latest_odom_pose;
                paired_odom_received_s = rc_.latest_odom_received_s;
            }
        }
        // 没有里程计就无法把点云插入地图（ROGMap 需要位姿做 raycast 起点）。
        if (!has_paired_odom) {
            if (performance_monitor_) {
                performance_monitor_->recordCloudDropNoOdom();
            }
            std::cout << YELLOW << " -- [ROS] No odom received, skip cloud callback." << RESET
                      << std::endl;
            return;
        }
        // odom 超时同样跳过：宁可丢帧，也不要用过期位姿把点云写到错误位置。
        if (cbk_t - paired_odom_received_s > cfg_.odom_timeout) {
            if (performance_monitor_) {
                performance_monitor_->recordCloudDropOdomTimeout();
            }
            std::cout << YELLOW << " -- [ROS] Odom timeout, skip cloud callback." << RESET
                      << std::endl;
            return;
        }
        // 反序列化放在锁外，避免长时间持锁阻塞 odomCallback。
        PointCloud temp_pc;
        const auto convert_start = std::chrono::steady_clock::now();
        pcl::fromROSMsg(*cloud_msg, temp_pc);
        const double convert_time_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - convert_start)
                                           .count();
        if (performance_monitor_) {
            performance_monitor_->recordCloudConvertTime(convert_time_ms);
        }
        if (temp_pc.empty()) {
            if (performance_monitor_) {
                performance_monitor_->recordCloudDropEmpty();
            }
            return;
        }
        // 入槽：整体替换上一帧未处理的数据，并记录与点云配对的那一帧 odom 的时间新鲜度。
        {
            std::lock_guard<std::mutex> lk(rc_.updete_lock);
            rc_.pc = std::move(temp_pc);
            rc_.pc_pose = paired_pose;
            rc_.pc_odom_age_ms = std::max(0.0, cbk_t - paired_odom_received_s) * 1000.0;
            rc_.unfinished_frame_cnt++;
            map_empty_ = false;
        }
        rc_.cv.notify_one();
    }

    /// 1 Hz 看门狗：只在「一帧点云都没收到过」时提示话题配置可能有误。
    /// 注意它不负责重启或恢复，纯粹的首次配置排障提示。
    void watchdogCallback() {
        if (map_empty_ && cfg_.ros_callback_en) {
            std::cout << YELLOW << " -- [ROG WARN] No point cloud input, check the topic name."
                      << RESET << std::endl;
        }
    }

    /// 析构路径：置停止位并唤醒，等 updateWorkerLoop 自然退出后 join。
    void stopUpdateWorker() {
        rc_.stop_worker.store(true);
        rc_.cv.notify_all();
        if (rc_.update_worker.joinable()) {
            rc_.update_worker.join();
        }
    }

    /// 后台更新线程主循环——整个在线建图链路的唯一入口。
    /// 语义：等待有点云 -> 取走最新一帧 -> 串行更新地图并生成只读快照。
    /// 因为整轮更新串行执行，ROGMap 内部的地图容器不需要额外的线程安全保护。
    void updateWorkerLoop() {
        while (!rc_.stop_worker.load()) {
            PointCloud temp_pc;
            Pose temp_pose;
            double temp_odom_age_ms = 0.0;
            int dropped = 0;
            {
                // 无数据时在此休眠，不占 CPU；唤醒条件是「有未处理帧」或「要求退出」。
                std::unique_lock<std::mutex> lk(rc_.updete_lock);
                rc_.cv.wait(lk,
                    [this]() { return rc_.stop_worker.load() || rc_.unfinished_frame_cnt > 0; });
                if (rc_.stop_worker.load()) {
                    break;
                }
                // 取出最新一帧并把计数清零：此处的 dropped 即「本次更新期间被覆盖掉的帧数 + 1」。
                dropped = rc_.unfinished_frame_cnt;
                temp_pc.swap(rc_.pc);
                temp_pose = rc_.pc_pose;
                temp_odom_age_ms = rc_.pc_odom_age_ms;
                rc_.unfinished_frame_cnt = 0;
            }
            // 丢帧说明建图已经跟不上点云频率，按 1 s 节流提示，避免刷屏。
            if (dropped > 1) {
                static double last_warn_t = 0.0;
                const double cur_t = now().seconds();
                if (cur_t - last_warn_t > 1.0) {
                    std::cout << YELLOW << " -- [ROG WARN] Unfinished frame cnt > 1 (dropped "
                              << (dropped - 1) << "), the map may not work in real-time" << RESET
                              << std::endl;
                    last_warn_t = cur_t;
                }
            }
            if (performance_monitor_) {
                performance_monitor_->recordValidCloud(temp_odom_age_ms);
            }
            {
                // map_io_mutex_ 覆盖整次更新（含 raycast、二维投影、ESDF 与快照生成）。
                std::lock_guard<std::mutex> io(map_io_mutex_);
                updateMapInternal(temp_pc, temp_pose);
            }
        }
    }

    /// 构造期初始化总入口，由各构造函数共同调用。执行顺序即依赖顺序：
    /// ROGMap::init() 建核心数据结构 -> 建订阅与更新线程。
    void initializeRos() {
        // TODO: The current implementation uses a lenient QoS configuration for message transmission.
        // 统一的宽松 QoS：BestEffort + KeepLast(1) + Volatile。
        // 对建图而言"最新一帧"远比"不丢帧"重要，因此不要求可靠传输。
        const rclcpp::QoS qos(rclcpp::QoS(1).best_effort().keep_last(1).durability_volatile());

        init();
        if (cfg_.ros_callback_en) {
            // OpenMP 仅用于 raycast 并行；这里限制为 2 线程，避免与宿主进程里的其他 OpenMP 团队
            // （如 odom_localizer）争抢核心。set_dynamic(0) 禁用动态调整，保证线程数稳定可预期。
#ifdef _OPENMP
            omp_set_dynamic(0);
            omp_set_num_threads(2);
#endif
            // odom 与 cloud 各自独立互斥组：两者回调可以并行，但同类回调不会重入。
            rc_.odom_me_cbk_group =
                createCallbackGroup(rclcpp::CallbackGroupType::MutuallyExclusive);
            rc_.cloud_me_cbk_group =
                createCallbackGroup(rclcpp::CallbackGroupType::MutuallyExclusive);
            rclcpp::SubscriptionOptions so;
            so.callback_group = rc_.odom_me_cbk_group;
            rc_.odom_sub = createSubscription<nav_msgs::msg::Odometry>(cfg_.odom_topic, qos,
                std::bind(&ROGMapROS::odomCallback, this, std::placeholders::_1), so);
            so.callback_group = rc_.cloud_me_cbk_group;
            // 开启进程内通信：点云发布者与本对象同进程时可省掉一次序列化/反序列化；
            // 跨进程（当前 nav_executor 与 small_point_lio 分属不同进程）时该设置自动失效，无副作用。
            so.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
            // 点云采用 SensorDataQoS + keep_last(1) + UniquePtr 回调：只保留最新一帧，且尽量零拷贝。
            rc_.cloud_sub = createSubscription<sensor_msgs::msg::PointCloud2>(
                cfg_.cloud_topic, rclcpp::SensorDataQoS().keep_last(1),
                [this](sensor_msgs::msg::PointCloud2::UniquePtr msg) {
                    this->cloudCallback(std::move(msg));
                },
                so);
            // 看门狗用独立回调组，保证它不会被长时间的点云/更新处理阻塞而漏报。
            rc_.update_cbk_group =
                createCallbackGroup(rclcpp::CallbackGroupType::MutuallyExclusive);
            rc_.update_timer = createWallTimer(std::chrono::seconds(1),
                std::bind(&ROGMapROS::watchdogCallback, this), rc_.update_cbk_group);
            // 启动唯一的后台更新线程；其生命周期由构造/析构配对管理（见 stopUpdateWorker）。
            rc_.stop_worker.store(false);
            rc_.update_worker = std::thread([this]() { this->updateWorkerLoop(); });
        }
    }

public:
    typedef shared_ptr<ROGMapROS> Ptr;

    /// 禁止拷贝：本类持有线程、互斥量与订阅句柄，复制没有意义。
    ROGMapROS(const ROGMapROS&) = delete;
    ROGMapROS& operator=(const ROGMapROS&) = delete;

    /// 析构必须回收更新线程，否则线程会在对象销毁后继续访问成员。
    ~ROGMapROS() {
        stopUpdateWorker();
    }

    /// 生命周期节点版本：适用于把地图挂到 nav2 风格的 LifecycleNode 上。
    ROGMapROS(const rclcpp_lifecycle::LifecycleNode::SharedPtr nh, const rog_map::Config& cfg)
        : lifecycle_nh_(nh) {
        bindNode(lifecycle_nh_);
        cfg_ = cfg;
        initializeRos();
    }

    /// 嵌入宿主节点的成员版本。宿主须在自身接口销毁前析构 ROGMapROS。
    /// 构造期间不调用 shared_from_this，也不建立宿主与地图之间的共享所有权环。
    ROGMapROS(rclcpp::Node& node, const rog_map::Config& cfg) {
        bindNode(&node);
        cfg_ = cfg;
        initializeRos();
    }

    /// 独立宿主版本：由外部拥有的普通节点持有本适配器。
    ROGMapROS(const rclcpp::Node::SharedPtr nh, const rog_map::Config& cfg) : nh_(nh) {
        bindNode(nh_);
        cfg_ = cfg;
        initializeRos();
    }

    /// 对外暴露规划器使用的只读地图接口（内部为 getQueryInterface() 的别名）。
    /// 规划侧拿到的只是不可变快照，不参与建图的加锁协议。
    std::shared_ptr<rog_map::MapQueryInterface> queryInterface() const {
        return getQueryInterface();
    }

};
} // namespace rog_map
#endif // ROG_MAP_ROS_HPP
