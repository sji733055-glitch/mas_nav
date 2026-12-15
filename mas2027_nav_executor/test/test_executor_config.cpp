#include <gtest/gtest.h>
#include <stdexcept>
#include "mas2027_nav_executor/config.hpp"
#include "mas2027_nav_executor/path_executor/reference_generator.hpp"
#include "mas2027_nav_executor/path_executor/path_executor.hpp"
#include "navigation_fixture.hpp"

namespace mas2027_nav_executor::test {
namespace {
class ExecutorConfig : public testing::Test {
protected:
    static void SetUpTestSuite() {
        rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite() {
        rclcpp::shutdown();
    }
    rclcpp::Node::SharedPtr node(
        const std::vector<rclcpp::Parameter>& overrides = {}, bool from_yaml = false) {
        rclcpp::NodeOptions options;
        options.parameter_overrides(overrides);
        if (from_yaml) {
            const std::string base = EXECUTOR_CONFIG_DIR;
            options.arguments(
                {"--ros-args", "--params-file", base + "/node_params.yaml", "--params-file",
                    base + "/planner_params.yaml", "--params-file", base + "/mpc_params.yaml"});
        }
        return std::make_shared<rclcpp::Node>("test_executor_configuration", options);
    }
};

TEST_F(ExecutorConfig, DeclaresDefaultsAndReadsAlreadyDeclaredValuesByPrefix) {
    auto ros = node();
    ros->declare_parameter<double>("navigation.control_rate_hz", 25.);
    NodeConfig config;
    config.loadFromRosNode(ros, "navigation");
    EXPECT_DOUBLE_EQ(config.control_rate_hz, 25.);
    EXPECT_FALSE(ros->has_parameter("node.control_rate_hz"));
    EXPECT_EQ(config.global_map_sub, "/global_map");
    EXPECT_EQ(config.local_map_sub, "/local_map");
    EXPECT_NO_THROW(config.loadFromRosNode(ros, "navigation"));
    PlannerConfig planner;
    EXPECT_NO_THROW(planner.loadFromRosNode(ros, "planner"));
    EXPECT_EQ(planner.optimizer.magnitudeBounds.size(), 3);
    EXPECT_EQ(planner.optimizer.penaltyWeights.size(), 5);
    EXPECT_GE(effectiveClearanceThreshold(planner.collision_dist),
        planner.swept_radius + planner.extra_margin);
}

TEST_F(ExecutorConfig, UsesActualYamlAndSingleClearancePolicy) {
    auto ros = node({rclcpp::Parameter("node.planner_frequency", 12.5),
                        rclcpp::Parameter("node.local_map_timeout_s", .75),
                        rclcpp::Parameter("planner.minco_optimizer.replan_period_s", .32),
                        rclcpp::Parameter("planner.recovery_server.escape_speed", .61),
                        rclcpp::Parameter("node.topics.local_map_sub", "/near_grid"),
                        rclcpp::Parameter("planner.minco_optimizer.collision_dist", .40),
                        rclcpp::Parameter("mpc.dt", .08)},
        true);
    NodeConfig config;
    config.loadFromRosNode(ros, "node");
    PlannerConfig planner;
    planner.loadFromRosNode(ros, "planner");
    TrackingConfig tracking;
    tracking.loadFromRosNode(ros, "mpc");
    auto params = executionParams(config, planner, tracking);
    const TaskManagerParams tasks{config, planner};
    EXPECT_DOUBLE_EQ(tasks.map_timeout_s, .75);
    EXPECT_DOUBLE_EQ(tasks.map_timeout_s, params.local_map_timeout_s);
    EXPECT_DOUBLE_EQ(tasks.replan_period_s, .32);
    EXPECT_DOUBLE_EQ(tasks.recovery.escape_speed, .61);
    EXPECT_EQ(config.local_map_sub, "/near_grid");
    EXPECT_DOUBLE_EQ(config.planner_frequency, 12.5);
    EXPECT_DOUBLE_EQ(params.collision_clearance, .40);
    EXPECT_DOUBLE_EQ(params.clearance_braking.deceleration, planner.braking.deceleration);
    EXPECT_DOUBLE_EQ(params.goal_approach.reaction_time, planner.goal_approach.reaction_time);
    EXPECT_DOUBLE_EQ(params.max_speed, config.max_speed);
    EXPECT_DOUBLE_EQ(tracking.mpc.dt, .08);
    EXPECT_EQ(tracking.mpc.horizon, 25);
    EXPECT_FALSE(ros->has_parameter("planner.frames.rog_frame"));
    EXPECT_FALSE(ros->has_parameter("node.rog_map_timeout_s"));
    EXPECT_FALSE(ros->has_parameter("node.output_in_body_frame"));
}

TEST_F(ExecutorConfig, RuntimeAccessAndTuningRespectTheLoadedPrefixes) {
    auto ros = node();
    NodeConfig{}.loadFromRosNode(ros, "navigation");
    TrackingConfig{}.loadFromRosNode(ros, "tracking");
    PlannerConfig planner;
    planner.loadFromRosNode(ros, "robot.planner");
    EXPECT_FALSE(
        ros->set_parameter(rclcpp::Parameter("navigation.odom_timeout_s", 0.1)).successful);
    EXPECT_FALSE(ros->set_parameter(rclcpp::Parameter("tracking.dt", 0.1)).successful);
    EXPECT_FALSE(ros->set_parameter(rclcpp::Parameter("robot.planner.use_smac", false)).successful);
    EXPECT_FALSE(ros->describe_parameter("robot.planner.smac_2d.esdf_weight").read_only);
    EXPECT_FALSE(planner.applyTuning({rclcpp::Parameter("planner.smac_2d.esdf_weight", -1.)}));
    EXPECT_TRUE(planner.applyTuning({rclcpp::Parameter("robot.planner.smac_2d.esdf_weight", 6.),
        rclcpp::Parameter("robot.planner.minco_optimizer.max_velocity", 2.0)}));
    EXPECT_DOUBLE_EQ(planner.search.esdf_weight, 6.);
    EXPECT_DOUBLE_EQ(planner.optimizer.magnitudeBounds[1], 2.);
}

TEST_F(ExecutorConfig, InvalidOverridesFailAtStartup) {
    for (const auto& param : {rclcpp::Parameter("node.planner_frequency", 0.),
             rclcpp::Parameter("node.control_rate_hz", NAN),
             rclcpp::Parameter("node.control_rate_hz", 1e-16),
             rclcpp::Parameter("node.local_map_timeout_s", -1.),
             rclcpp::Parameter("node.chassis_mode", 256),
             rclcpp::Parameter("node.map_source", "online")}) {
        auto ros = node({param});
        EXPECT_THROW(NodeConfig{}.loadFromRosNode(ros, "node"), std::invalid_argument);
    }
    for (const auto& param :
        {rclcpp::Parameter("mpc.dt", 0.), rclcpp::Parameter("mpc.lookahead_time", -1.),
            rclcpp::Parameter("mpc.weights.state", std::vector<double>{1.0, 2.0}),
            rclcpp::Parameter("mpc.constraints.velocity.x.min", 5.)}) {
        auto ros = node({param});
        EXPECT_THROW(TrackingConfig{}.loadFromRosNode(ros, "mpc"), std::invalid_argument);
    }
    auto ros = node({rclcpp::Parameter("planner.minco_optimizer.collision_dist", .2)});
    EXPECT_THROW(PlannerConfig{}.loadFromRosNode(ros, "planner"), std::invalid_argument);
}

TEST_F(ExecutorConfig, TuningIsAtomicAndRetainsStartupOnlyParameters) {
    PlannerConfig config;
    config.loadFromRosNode(node(), "planner");
    const auto old = config.optimizer.max_vel;
    EXPECT_THROW(config.applyTuning({rclcpp::Parameter("planner.minco_optimizer.max_velocity", 3.3),
                     rclcpp::Parameter("planner.smac_2d.esdf_decay", -0.1)}),
        std::invalid_argument);
    EXPECT_DOUBLE_EQ(config.optimizer.max_vel, old);
    EXPECT_THROW(
        config.applyTuning({rclcpp::Parameter("planner.minco_optimizer.collision_dist", .2)}),
        std::invalid_argument);
    config.applyTuning({rclcpp::Parameter("planner.minco_optimizer.max_velocity", 2.3),
        rclcpp::Parameter("planner.smac_2d.use_esdf_cost", false),
        rclcpp::Parameter("planner.smac_2d.esdf_decay", 1.2)});
    EXPECT_DOUBLE_EQ(config.optimizer.max_vel, 2.3);
    EXPECT_DOUBLE_EQ(config.optimizer.magnitudeBounds(1), 2.3);
    EXPECT_DOUBLE_EQ(config.search.esdf_decay, 1.2);
    EXPECT_FALSE(config.search.use_esdf_cost);
}

TEST(Controller, BothReferencesUseAcceptedSamplingInterval) {
    MPCConfig mpc;
    mpc.dt = .1;
    mpc.horizon = 3;
    PathExecutorParams params;
    params.odom_frame = "odom";
    params.goal_approach.deceleration = 0.;
    ReferenceGenerator generator(mpc, params);
    ExecutorInput input;
    auto plan = std::make_shared<TrajectoryPlan>();
    auto trajectory = std::make_shared<interfaces::msg::MpcPositionCommand>();
    trajectory->header.frame_id = "odom";
    trajectory->cmds.resize(6);
    for (size_t i = 0; i < trajectory->cmds.size(); ++i) {
        trajectory->cmds[i].position.x = static_cast<double>(i);
        trajectory->cmds[i].velocity.x = 10.;
    }
    plan->sample_dt_s = .1;
    plan->trajectory = trajectory;
    input.plan = plan;
    std::vector<ReferencePoint> samples;
    ASSERT_TRUE(generator.generate(input, State{}, {}, samples));
    ASSERT_EQ(samples.size(), 3U);
    EXPECT_NEAR(samples[2].pos.x(), 2., 1e-7);
    ASSERT_TRUE(generator.generate(input, State{}, {.5, .5, .5}, samples));
    EXPECT_NEAR(samples[2].pos.x(), 1., 1e-7);
    EXPECT_NEAR(samples[1].vel.x(), 5., 1e-7);
    EXPECT_FALSE(generator.generate(input, State{}, {1.0, 0., 1.}, samples));
    plan->sample_dt_s = 0;
    EXPECT_FALSE(generator.generate(input, State{}, {}, samples));
    trajectory->header.frame_id = "map";
    plan->sample_dt_s = .1;
    EXPECT_FALSE(generator.generate(input, State{}, {}, samples));
}

TEST(Controller, VelocityAlwaysFollowsTheRotatingBaseLink) {
    const auto snapshot = readySnapshot();
    auto pose = odometry();
    NodeConfig node;
    PlannerConfig planner;
    TrackingConfig tracking;
    PathExecutor tracker(tracking.mpc, executionParams(node, planner, tracking));
    auto trajectory = std::make_shared<interfaces::msg::MpcPositionCommand>();
    trajectory->header = pose->header;
    trajectory->cmds.resize(41);
    for (size_t i = 0; i < trajectory->cmds.size(); ++i) {
        trajectory->cmds[i].position.x = i * .05;
        trajectory->cmds[i].velocity.x = 1.0;
    }
    auto plan = std::make_shared<TrajectoryPlan>();
    plan->map_source_id = snapshot.map_source_id;
    plan->trajectory = trajectory;
    plan->sample_dt_s = .05;
    plan->valid_until_s = 12.0;
    ExecutorInput input;
    input.plan = plan;
    input.odom = pose;
    input.environment = ExecutionEnvironment::fromSnapshot(snapshot);
    input.stamp = rclcpp::Time(pose->header.stamp);
    input.allow_motion = true;
    // 同一条 odom +X 路线，base_link 的朝向每次改变 90°。
    for (const double yaw : {0.0, M_PI_2, M_PI, -M_PI_2}) {
        SCOPED_TRACE(yaw);
        pose->pose.pose.orientation = transform(0, 0, yaw).transform.rotation;
        const auto result = tracker.computeCommand(input);
        ASSERT_EQ(result.status, ExecutorStatus::PUBLISHED);
        const auto& v = result.command.linear;
        EXPECT_GT(std::cos(yaw) * v.x - std::sin(yaw) * v.y, .01);
        EXPECT_NEAR(std::sin(yaw) * v.x + std::cos(yaw) * v.y, 0., 1e-6);
    }
    pose->child_frame_id = "base_footprint";
    const auto rejected = tracker.computeCommand(input);
    EXPECT_EQ(rejected.status, ExecutorStatus::WAITING_INPUT);
    EXPECT_EQ(rejected.command, geometry_msgs::msg::Twist());
}

TEST(Controller, RejectsRevokedAndExpiredCommands) {
    const auto snapshot = readySnapshot();
    NodeConfig node;
    PlannerConfig planner;
    TrackingConfig tracking;
    PathExecutor tracker(tracking.mpc, executionParams(node, planner, tracking));
    auto plan = std::make_shared<TrajectoryPlan>();
    auto trajectory = std::make_shared<interfaces::msg::MpcPositionCommand>();
    trajectory->header = snapshot.odometry->header;
    trajectory->cmds.resize(3);
    plan->map_source_id = snapshot.map_source_id;
    plan->trajectory = trajectory;
    plan->sample_dt_s = .05;
    plan->valid_until_s = 10.1;
    ExecutorInput input;
    input.odom = snapshot.odometry;
    input.environment = ExecutionEnvironment::fromSnapshot(snapshot);
    input.stamp = rclcpp::Time(10, 200000000, RCL_ROS_TIME);
    input.plan = plan;
    input.allow_motion = true;
    auto result = tracker.computeCommand(input);
    EXPECT_EQ(result.status, ExecutorStatus::TRAJECTORY_STALE);
    EXPECT_EQ(result.command, geometry_msgs::msg::Twist());
    input.stamp = rclcpp::Time(10, 0, RCL_ROS_TIME);
    input.allow_motion = false;
    result = tracker.computeCommand(input);
    EXPECT_EQ(result.status, ExecutorStatus::WAITING_INPUT);
    EXPECT_EQ(result.command, geometry_msgs::msg::Twist());
}
} // namespace
} // namespace mas2027_nav_executor::test
