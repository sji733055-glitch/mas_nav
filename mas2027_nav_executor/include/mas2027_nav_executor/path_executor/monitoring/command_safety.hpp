#pragma once

#include <memory>
#include <string>

#include "mas2027_nav_executor/common/clearance_gate.hpp"
#include "mas2027_nav_executor/path_executor/mpc/mpc_types.hpp"
#include "mas2027_nav_executor/path_executor/state/execution_state.hpp"
#include "mas2027_nav_executor/environment/map_query.hpp"

namespace mas2027_nav_executor {

/// 命令门（checkCommandSafety）命中了哪一条判据：原先只返回 ExecutorStatus，
/// 地图缺失、TF 查不到、净空不足在日志里无法区分，故用本结构体带出成因。
struct CommandSafetyDetail {
    /// 命中的判据名（固定字符串，便于 grep/统计）：
    ///   "none"                   通过
    ///   "grid_or_frame_missing"  所需先验 cost 图或只读障碍查询缺失
    ///   "local_map_stale"          局部图 快照时间戳缺失或超时
    ///   "tf_unavailable"         输入包缺少本拍 map↔odom 变换
    ///   "clearance"              局部图 净空在指令方向上不满足要求
    const char* reason{"none"};
    /// 与 reason 对应的量：净空不足时是实测距离与要求值（m），时间为秒，其余为 0。
    double value{0.0};
    double threshold{0.0};
};

// 检查本周期的地图变换、局部观测时效及运动方向上的净空。
ExecutorStatus checkCommandSafety(const ExecutionEnvironment& environment,
    double collision_clearance, double local_map_timeout_s, double dt, const State& current,
    const Control& control, const rclcpp::Time& stamp, CommandSafetyDetail* detail = nullptr,
    const ClearanceBrakingParams& braking = {});

} // namespace mas2027_nav_executor
