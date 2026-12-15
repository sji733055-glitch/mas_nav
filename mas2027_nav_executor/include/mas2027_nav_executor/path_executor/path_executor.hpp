#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mas2027_nav_executor/config.hpp"
#include "mas2027_nav_executor/path_executor/reference_generator.hpp"
#include "mas2027_nav_executor/path_executor/monitoring/command_safety.hpp"
#include "mas2027_nav_executor/path_executor/monitoring/tracking_monitor.hpp"
#include "mas2027_nav_executor/path_executor/mpc/mpc_solver.hpp"
#include "mas2027_nav_executor/path_executor/state/execution_state.hpp"
#include "mas2027_nav_executor/environment/map_query.hpp"

namespace mas2027_nav_executor {

// Owns the MPC and the whole trajectory-tracking step: staleness check, frame
// validation, reference sampling, solve, and body-frame velocity conversion.
class PathExecutor final {
public:
    PathExecutor(const MPCConfig& config, const PathExecutorParams& params);

    ExecutorOutput computeCommand(const ExecutorInput& input);

    /// 最近一次 computeCommand 里命令门的判据归因（哪一条把指令否决掉的）。
    /// 只读快照，供 nav_executor_node 打日志用；reason=="none" 表示上一次未被否决。
    const CommandSafetyDetail& lastSafetyDetail() const {
        return last_safety_detail_;
    }

private:
    MPCConfig config_;
    PathExecutorParams params_;
    TrackingMonitor tracking_monitor_;
    ReferenceGenerator generator_;
    std::unique_ptr<MpcSolver> solver_;
    std::vector<ReferencePoint> reference_buffer_, slower_reference_buffer_;
    std::vector<State> prediction_buffer_;
    std::vector<double> time_scales_buffer_;
    CommandSafetyDetail last_safety_detail_{};
};

} // namespace mas2027_nav_executor
