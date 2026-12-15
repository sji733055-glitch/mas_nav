#pragma once
#include "mas2027_nav_executor/common/polyline_point_index.hpp"
#include "mas2027_nav_executor/config.hpp"
#include "mas2027_nav_executor/path_executor/mpc/mpc_types.hpp"
#include "mas2027_nav_executor/path_executor/state/execution_state.hpp"

namespace mas2027_nav_executor {

// 按已接纳轨迹的实际采样间隔生成 MPC 参考。两次求解复用同一份弧长和索引。
class ReferenceGenerator {
public:
    ReferenceGenerator(const MPCConfig& mpc, const PathExecutorParams& params)
        : config_(mpc), params_(params) {}
    bool generate(const ExecutorInput& input, const State& current,
        const std::vector<double>& time_scales, std::vector<ReferencePoint>& reference,
        ExecutorOutput* diagnostics = nullptr);

private:
    void indexCommands(const std::vector<interfaces::msg::PositionCommand>& commands);
    /// 按剩余弧长给参考速度封顶（只改速度，不改位置/航向）。
    /// 返回是否真的封了顶，并带回最紧的一处剩余距离与允许速度。
    bool applyGoalApproachCap(std::vector<ReferencePoint>& reference,
        const std::vector<interfaces::msg::PositionCommand>& commands,
        double* remaining_out = nullptr, double* allowed_out = nullptr) const;

    bool applyClearanceSpeedCap(std::vector<ReferencePoint>& reference, double base_clearance,
        const nav_grid::MapQueryInterface* obstacles) const;

    bool sampleReference(const std::vector<interfaces::msg::PositionCommand>& commands,
        double planner_dt, size_t nearest_index, const std::vector<double>& time_scales,
        std::vector<ReferencePoint>& reference) const;

    MPCConfig config_;
    PathExecutorParams params_;
    std::weak_ptr<const TrajectoryPlan> indexed_;
    std::vector<double> command_arc_;
    PolylinePointIndex command_index_;
    size_t nearest_hint_{0};
};
} // namespace mas2027_nav_executor
