#include "mas2027_nav_executor/path_planner/search/global_path_searcher.hpp"

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "mas2027_nav_executor/config.hpp"
#include "minco_core/header.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <string>

namespace minco_planner {

namespace {

bool projectStartToFreeCell(const nav_grid::QueryPtr& map, unsigned int& mx, unsigned int& my) {
    if (!map || map->isFree(mx, my)) {
        return true;
    }
    const unsigned int nx = map->sizeX();
    const unsigned int ny = map->sizeY();
    const int dx4[4] = {1, -1, 0, 0};
    const int dy4[4] = {0, 0, 1, -1};
    for (int k = 0; k < 4; ++k) {
        int sx = static_cast<int>(mx) + dx4[k];
        int sy = static_cast<int>(my) + dy4[k];
        if (sx < 0 || sy < 0 || sx >= static_cast<int>(nx) || sy >= static_cast<int>(ny)) {
            continue;
        }
        if (map->isFree(static_cast<unsigned int>(sx), static_cast<unsigned int>(sy))) {
            mx = static_cast<unsigned int>(sx);
            my = static_cast<unsigned int>(sy);
            return true;
        }
    }
    constexpr int kMaxRadius = 50;
    for (int r = 1; r <= kMaxRadius; ++r) {
        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                if (std::abs(dx) != r && std::abs(dy) != r) {
                    continue;
                }
                int cx = static_cast<int>(mx) + dx;
                int cy = static_cast<int>(my) + dy;
                if (cx < 0 || cy < 0 || cx >= static_cast<int>(nx) || cy >= static_cast<int>(ny)) {
                    continue;
                }
                if (map->isFree(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy))) {
                    mx = static_cast<unsigned int>(cx);
                    my = static_cast<unsigned int>(cy);
                    return true;
                }
            }
        }
    }
    return false;
}

bool cellHasSearchClearance(
    const nav_grid::QueryPtr& map, unsigned int mx, unsigned int my, double required_clearance) {
    if (!map || !(required_clearance > 0.0)) {
        return true;
    }
    double wx = 0.0;
    double wy = 0.0;
    map->mapToWorld(mx, my, wx, wy);
    const auto field = map->query({wx, wy, 0.0});
    return field.ok && std::isfinite(field.distance) &&
           static_cast<float>(field.distance) >= static_cast<float>(required_clearance);
}

// USTC's planner ejects both start and goal from the obstacle before search.
// The existing projectStartToFreeCell() only looks at cost; a start cell that
// is free but within the search ESDF threshold still makes SMAC reject with
// iterations=1. Search outward for a nearby cell that satisfies both cost and
// clearance, but keep the shift bounded so the global path stays attached to
// the robot. The local planner still starts from the actual measured pose.
bool projectStartToSearchableCell(const nav_grid::QueryPtr& map, unsigned int& mx, unsigned int& my,
    double required_clearance, double max_shift) {
    if (!map || !(required_clearance > 0.0) || !(max_shift > 0.0)) {
        return true;
    }
    if (map->isFree(mx, my) && cellHasSearchClearance(map, mx, my, required_clearance)) {
        return true;
    }
    const double resolution = map->resolution();
    if (!std::isfinite(resolution) || resolution <= 1.0e-6) {
        return false;
    }
    const int max_radius = std::max(1, static_cast<int>(std::ceil(max_shift / resolution)));
    const int nx = static_cast<int>(map->sizeX());
    const int ny = static_cast<int>(map->sizeY());
    for (int radius = 1; radius <= max_radius; ++radius) {
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                if (std::abs(dx) != radius && std::abs(dy) != radius) {
                    continue;
                }
                if (std::hypot(static_cast<double>(dx) * resolution,
                        static_cast<double>(dy) * resolution) > max_shift + 1.0e-9) {
                    continue;
                }
                const int cx = static_cast<int>(mx) + dx;
                const int cy = static_cast<int>(my) + dy;
                if (cx < 0 || cy < 0 || cx >= nx || cy >= ny) {
                    continue;
                }
                const auto ux = static_cast<unsigned int>(cx);
                const auto uy = static_cast<unsigned int>(cy);
                if (!map->isFree(ux, uy) ||
                    !cellHasSearchClearance(map, ux, uy, required_clearance)) {
                    continue;
                }
                mx = ux;
                my = uy;
                return true;
            }
        }
    }
    return false;
}

const char* cellCostLabel(const unsigned char cost) {
    if (cost == kUnknownCost) {
        return "unknown";
    }
    if (cost >= kInscribedCost) {
        return "blocked/inflated";
    }
    if (cost > 128u) {
        return "high-cost";
    }
    return "free";
}

bool smacTraversableCost(const unsigned char cost, const bool allow_unknown) {
    if (cost == kUnknownCost) {
        return allow_unknown;
    }
    return cost < kInscribedCost;
}

// 目标格本身不可通行或净空不足时，沿 start→goal 的方向从目标往后退，
// 找最近一个满足搜索净空的可通行格作为接近点。搜索路径仍然经过完整
// SMAC/MINCO 安全和地形校验；这里只避免整个目标因为最后一格被直接拒掉。
bool findGoalApproach(const nav_grid::QueryPtr& query, const geometry_msgs::msg::Pose& start,
    const geometry_msgs::msg::Pose& goal, double required_clearance, bool allow_unknown,
    double max_shorten, geometry_msgs::msg::Pose& approach, double& shorten_distance) {
    if (!query || !(required_clearance > 0.0) || !(max_shorten > 0.0) ||
        !std::isfinite(start.position.x) || !std::isfinite(start.position.y) ||
        !std::isfinite(goal.position.x) || !std::isfinite(goal.position.y)) {
        return false;
    }

    unsigned int sx = 0U;
    unsigned int sy = 0U;
    unsigned int gx = 0U;
    unsigned int gy = 0U;
    if (!query->worldToMap(start.position.x, start.position.y, sx, sy) ||
        !query->worldToMap(goal.position.x, goal.position.y, gx, gy)) {
        return false;
    }

    const double dx = start.position.x - goal.position.x;
    const double dy = start.position.y - goal.position.y;
    const double length = std::hypot(dx, dy);
    if (!std::isfinite(length) || length <= 1e-6) {
        return false;
    }
    const double ux = dx / length;
    const double uy = dy / length;
    const double resolution = query->resolution();
    const double step =
        (std::isfinite(resolution) && resolution > 1e-6) ? std::max(0.05, resolution) : 0.05;

    for (double distance = step; distance <= max_shorten + 1e-9 && distance < length;
         distance += step) {
        const double wx = goal.position.x + ux * distance;
        const double wy = goal.position.y + uy * distance;
        unsigned int mx = 0U;
        unsigned int my = 0U;
        if (!query->worldToMap(wx, wy, mx, my)) {
            continue;
        }
        // A zero-length approach path is not useful: if the robot is already on the
        // only safe cell, let the normal fallback/recovery path handle the
        // blockage.
        if (mx == sx && my == sy) {
            continue;
        }
        if (!smacTraversableCost(query->value(mx, my), allow_unknown)) {
            continue;
        }
        // SMAC checks the ESDF at the cell center, not at the arbitrary point on
        // the ray. Query and command the cell center so the approach endpoint is
        // exactly the cell the search will accept.
        double cx = 0.0;
        double cy = 0.0;
        query->mapToWorld(mx, my, cx, cy);
        const auto clearance = query->query({cx, cy, 0.0});
        if (!clearance.ok || !std::isfinite(clearance.distance) ||
            static_cast<float>(clearance.distance) < static_cast<float>(required_clearance)) {
            continue;
        }
        approach = goal;
        approach.position.x = cx;
        approach.position.y = cy;
        shorten_distance = std::hypot(cx - goal.position.x, cy - goal.position.y);
        return true;
    }
    return false;
}

// 在目标格被占据、且沿 start→goal 的直线接近点也找不到时，退化为在目标周围
// 的环带内寻找最近的可通行格。只接受朝机器人一侧的候选，避免把目标“弹出”
// 到墙的另一面；如果目标周围只有远侧自由格，仍交给子目标回退处理。
bool findGoalEjection(const nav_grid::QueryPtr& query, const geometry_msgs::msg::Pose& start,
    const geometry_msgs::msg::Pose& goal, double required_clearance, bool allow_unknown,
    double max_shift, geometry_msgs::msg::Pose& ejected, double& shift_distance,
    bool& used_radial) {
    used_radial = false;
    if (!query || !(required_clearance > 0.0) || !(max_shift > 0.0) ||
        !std::isfinite(start.position.x) || !std::isfinite(start.position.y) ||
        !std::isfinite(goal.position.x) || !std::isfinite(goal.position.y)) {
        return false;
    }
    unsigned int sx = 0U;
    unsigned int sy = 0U;
    unsigned int gx = 0U;
    unsigned int gy = 0U;
    if (!query->worldToMap(start.position.x, start.position.y, sx, sy) ||
        !query->worldToMap(goal.position.x, goal.position.y, gx, gy)) {
        return false;
    }
    const double resolution = query->resolution();
    if (!std::isfinite(resolution) || resolution <= 1.0e-6) {
        return false;
    }
    const Eigen::Vector2d goal_xy(goal.position.x, goal.position.y);
    const Eigen::Vector2d start_xy(start.position.x, start.position.y);
    const Eigen::Vector2d toward_start = start_xy - goal_xy;
    const double toward_start_norm = toward_start.norm();
    if (!(toward_start_norm > 1.0e-6)) {
        return false;
    }
    const Eigen::Vector2d toward_start_unit = toward_start / toward_start_norm;
    const int max_radius = std::max(1, static_cast<int>(std::ceil(max_shift / resolution)));
    const int nx = static_cast<int>(query->sizeX());
    const int ny = static_cast<int>(query->sizeY());

    double best_score = std::numeric_limits<double>::infinity();
    for (int radius = 1; radius <= max_radius; ++radius) {
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                if (std::abs(dx) != radius && std::abs(dy) != radius) {
                    continue;
                }
                const int cx = static_cast<int>(gx) + dx;
                const int cy = static_cast<int>(gy) + dy;
                if (cx < 0 || cy < 0 || cx >= nx || cy >= ny) {
                    continue;
                }
                if (cx == static_cast<int>(sx) && cy == static_cast<int>(sy)) {
                    continue;
                }
                double wx = 0.0;
                double wy = 0.0;
                query->mapToWorld(
                    static_cast<unsigned int>(cx), static_cast<unsigned int>(cy), wx, wy);
                const double shift = std::hypot(wx - goal.position.x, wy - goal.position.y);
                if (shift > max_shift + 1.0e-9) {
                    continue;
                }
                // Keep the ejection on the robot side of the goal. This is what
                // distinguishes a valid approach point from a free cell behind the
                // wall.
                const double side = Eigen::Vector2d(wx - goal.position.x, wy - goal.position.y)
                                        .dot(toward_start_unit);
                if (side < -0.05) {
                    continue;
                }
                const auto ux = static_cast<unsigned int>(cx);
                const auto uy = static_cast<unsigned int>(cy);
                if (!smacTraversableCost(query->value(ux, uy), allow_unknown)) {
                    continue;
                }
                const auto field = query->query({wx, wy, 0.0});
                if (!field.ok || !std::isfinite(field.distance) ||
                    static_cast<float>(field.distance) < static_cast<float>(required_clearance)) {
                    continue;
                }
                // Among candidates on the same ring, prefer the one closest to the
                // robot; that is the shortest detour around the blocked goal.
                const double score =
                    shift + 0.05 * std::hypot(wx - start.position.x, wy - start.position.y);
                if (score < best_score) {
                    best_score = score;
                    ejected = goal;
                    ejected.position.x = wx;
                    ejected.position.y = wy;
                    shift_distance = shift;
                    used_radial = true;
                }
            }
        }
        if (used_radial) {
            return true;
        }
    }
    return false;
}

bool knownBlockedWithoutEjection(const nav_grid::QueryPtr& query,
    const geometry_msgs::msg::Pose& start, const geometry_msgs::msg::Pose& goal,
    double required_clearance, bool allow_unknown, double max_shorten) {
    if (!query || !(required_clearance > 0.0) || !(max_shorten > 0.0))
        return false;
    unsigned int gx = 0U, gy = 0U;
    if (!query->worldToMap(goal.position.x, goal.position.y, gx, gy) ||
        smacTraversableCost(query->value(gx, gy), allow_unknown)) {
        return false;
    }
    geometry_msgs::msg::Pose approach;
    double shorten_distance = 0.0;
    bool radial = false;
    return !findGoalApproach(query, start, goal, required_clearance, allow_unknown, max_shorten,
               approach, shorten_distance) &&
           !findGoalEjection(query, start, goal, required_clearance, allow_unknown, max_shorten,
               approach, shorten_distance, radial);
}

bool hasCompleteApproachWindow(
    const nav_grid::QueryPtr& query, const geometry_msgs::msg::Pose& goal, double max_shorten) {
    if (!query || !(max_shorten > 0.0))
        return false;
    unsigned int gx = 0U, gy = 0U;
    const double x = goal.position.x, y = goal.position.y;
    if (!query->worldToMap(x, y, gx, gy))
        return false;
    const double margin = max_shorten + query->resolution();
    const double left = x - query->originX();
    const double bottom = y - query->originY();
    const double right = query->sizeX() * query->resolution() - left;
    const double top = query->sizeY() * query->resolution() - bottom;
    return std::min({left, bottom, right, top}) > margin;
}

void logCellDiagnostics(const rclcpp::Logger& logger, const nav_grid::QueryPtr& query,
    const std::string& source, const std::string& label, unsigned int mx, unsigned int my,
    bool allow_unknown, double minimum_clearance = 0.0) {
    if (!query || !query->isValid(mx, my)) {
        RCLCPP_WARN(logger, "[MincoPlanner] %s %s cell=(%u,%u) is invalid for map size=%ux%u",
            source.c_str(), label.c_str(), mx, my, query ? query->sizeX() : 0U,
            query ? query->sizeY() : 0U);
        return;
    }

    double wx = 0.0;
    double wy = 0.0;
    query->mapToWorld(mx, my, wx, wy);
    const unsigned char cost = query->value(mx, my);
    const auto field = query->query({wx, wy, 0.0});
    const bool field_ok = field.ok && std::isfinite(field.distance);
    const bool cost_traversable = smacTraversableCost(cost, allow_unknown);
    const bool clearance_ok =
        minimum_clearance <= 0.0 ||
        (field_ok && static_cast<float>(field.distance) >= static_cast<float>(minimum_clearance));

    int valid = 0;
    int unknown = 0;
    int free = 0;
    int blocked = 0;
    int cost_traversable_count = 0;
    int invalid = 0;
    constexpr int kRadius = 2;
    for (int dy = -kRadius; dy <= kRadius; ++dy) {
        for (int dx = -kRadius; dx <= kRadius; ++dx) {
            const int cx = static_cast<int>(mx) + dx;
            const int cy = static_cast<int>(my) + dy;
            if (cx < 0 || cy < 0 || cx >= static_cast<int>(query->sizeX()) ||
                cy >= static_cast<int>(query->sizeY())) {
                ++invalid;
                continue;
            }
            const unsigned int ux = static_cast<unsigned int>(cx);
            const unsigned int uy = static_cast<unsigned int>(cy);
            const unsigned char nb_cost = query->value(ux, uy);
            ++valid;
            if (nb_cost == kUnknownCost) {
                ++unknown;
            } else if (nb_cost >= kInscribedCost) {
                ++blocked;
            } else {
                ++free;
            }
            if (smacTraversableCost(nb_cost, allow_unknown)) {
                ++cost_traversable_count;
            }
        }
    }

    RCLCPP_WARN(logger,
        "[MincoPlanner] %s %s diag: cell=(%u,%u) world=(%.3f,%.3f) cost=%u(%s) "
        "query_free=%s "
        "cost_traversable=%s smac_traversable=%s clearance=%.3f "
        "minimum_clearance=%.3f "
        "field_status=%s revision=%llu "
        "allow_unknown=%s 5x5(valid=%d invalid=%d free=%d unknown=%d blocked=%d "
        "cost_traversable=%d)",
        source.c_str(), label.c_str(), mx, my, wx, wy, static_cast<unsigned int>(cost),
        cellCostLabel(cost), query->isFree(mx, my) ? "true" : "false",
        cost_traversable ? "true" : "false", cost_traversable && clearance_ok ? "true" : "false",
        field.distance, minimum_clearance, nav_grid::queryStatusName(field.status),
        static_cast<unsigned long long>(field.revision), allow_unknown ? "true" : "false", valid,
        invalid, free, unknown, blocked, cost_traversable_count);
}

} // namespace

void GlobalPathSearcher::configure(
    const mas2027_nav_executor::SearchConfig& config, rclcpp::Logger logger) {
    logger_ = std::move(logger);
    use_smac_ = config.use_smac;
    astar_.reset();
    smac_.reset();
    allow_unknown_ = config.allow_unknown;
    tolerance_ = config.tolerance;
    goal_approach_max_shorten_ = config.goal_approach_max_shorten;
    if (use_smac_) {
        smac_ = std::make_unique<mas2027_nav_executor::smac::SmacPlanner2DSimple>();
        smac_->configure(logger_);
        smac_->setParameters(allow_unknown_, 1000000, static_cast<float>(tolerance_));
        updateCosts(config);
    } else {
        astar_ = std::make_unique<Astar>();
    }
}

void GlobalPathSearcher::updateCosts(const mas2027_nav_executor::SearchConfig& config) {
    if (!smac_)
        return;
    smac_->setESDFParameters(
        config.use_esdf_cost, config.esdf_weight, config.esdf_decay, config.esdf_max_cost);
    smac_->setMinimumClearance(config.minimum_clearance);
}

bool GlobalPathSearcher::plan(const mas2027_nav_executor::PlanningRequest& request,
    mas2027_nav_executor::GlobalPath& path, std::function<bool()> cancel_checker) {
    path.clear();
    last_goal_invalid_ = last_goal_blocked_retryable_ = last_goal_shifted_ = false;
    const auto& input = request.input;
    const auto& query = input.prior_query;
    const auto& output_frame = input.global_frame;
    if (!query || !input.odometry || !input.planning_to_prior ||
        request.goal.header.frame_id != output_frame ||
        input.odometry->header.frame_id != input.frame)
        return false;
    geometry_msgs::msg::PoseStamped odom, mapped;
    odom.header = input.odometry->header;
    odom.pose = input.odometry->pose.pose;
    tf2::doTransform(odom, mapped, input.priorTransform());
    const auto& start = mapped.pose;
    const auto& goal = request.goal.pose;
    auto header = request.goal.header;
    header.stamp = input.odometry->header.stamp;
    const std::string failure_source = "GlobalMap";
    bool goal_shifted = false;
    double wx = start.position.x;
    double wy = start.position.y;
    unsigned int mx_start = 0;
    unsigned int my_start = 0;
    if (!query->worldToMap(wx, wy, mx_start, my_start)) {
        RCLCPP_ERROR(logger_,
            "%s worldToMap failed for start world coordinates (%.2f, %.2f). "
            "map size=%ux%u origin=(%.3f, %.3f) resolution=%.3f frame=%s",
            failure_source.c_str(), wx, wy, query->sizeX(), query->sizeY(), query->originX(),
            query->originY(), query->resolution(), output_frame.c_str());
        return false;
    }

    const unsigned int raw_mx_start = mx_start;
    const unsigned int raw_my_start = my_start;
    if (!projectStartToFreeCell(query, mx_start, my_start)) {
        RCLCPP_ERROR(logger_,
            "%s failed to project start cell to a traversable free cell "
            "near world coordinates (%.2f, %.2f)",
            failure_source.c_str(), wx, wy);
        logCellDiagnostics(logger_, query, failure_source, "start(raw)", raw_mx_start, raw_my_start,
            allow_unknown_);
        return false;
    }

    // The cost-projected start can still be inside SMAC's ESDF exclusion band.
    // Move it to a nearby searchable cell before invoking SMAC; otherwise the
    // search logs a misleading "open set exhausted" with iterations=1.
    const double start_clearance_required =
        (use_smac_ && smac_) ? static_cast<double>(smac_->minimumClearance()) : 0.0;
    constexpr double kStartSearchShiftMax = 0.6; // metres; local planner keeps the real pose
    const unsigned int cost_projected_mx_start = mx_start;
    const unsigned int cost_projected_my_start = my_start;
    if (start_clearance_required > 0.0 && !projectStartToSearchableCell(query, mx_start, my_start,
                                              start_clearance_required, kStartSearchShiftMax)) {
        RCLCPP_WARN(logger_,
            "%s start cell=(%u,%u) has insufficient search clearance at "
            "%.3f m and no "
            "searchable cell exists within %.2f m; leaving the start to "
            "the local escape path.",
            failure_source.c_str(), mx_start, my_start, start_clearance_required,
            kStartSearchShiftMax);
        mx_start = cost_projected_mx_start;
        my_start = cost_projected_my_start;
    } else if (mx_start != cost_projected_mx_start || my_start != cost_projected_my_start) {
        double raw_x = 0.0;
        double raw_y = 0.0;
        double used_x = 0.0;
        double used_y = 0.0;
        query->mapToWorld(cost_projected_mx_start, cost_projected_my_start, raw_x, raw_y);
        query->mapToWorld(mx_start, my_start, used_x, used_y);
        RCLCPP_WARN(logger_,
            "%s start cell=(%u,%u) is below search clearance %.3f m; using nearby "
            "start cell=(%u,%u) shifted %.3f m.",
            failure_source.c_str(), cost_projected_mx_start, cost_projected_my_start,
            start_clearance_required, mx_start, my_start,
            std::hypot(used_x - raw_x, used_y - raw_y));
    }

    wx = goal.position.x;
    wy = goal.position.y;
    unsigned int mx_goal = 0;
    unsigned int my_goal = 0;
    if (!query->worldToMap(wx, wy, mx_goal, my_goal)) {
        RCLCPP_ERROR(logger_,
            "%s worldToMap failed for goal world coordinates (%.2f, %.2f). "
            "map size=%ux%u origin=(%.3f, %.3f) resolution=%.3f frame=%s",
            failure_source.c_str(), wx, wy, query->sizeX(), query->sizeY(), query->originX(),
            query->originY(), query->resolution(), output_frame.c_str());
        return false;
    }
    // If the requested goal cell is blocked or has insufficient search clearance,
    // keep the same search/validation chain but move the endpoint to a nearby
    // cell that the search can actually accept. First retreat along the
    // start->goal line; if the whole line is blocked, search a ring around the
    // goal on the robot side. This is still an approach endpoint, not a relaxed
    // safety gate.
    geometry_msgs::msg::Pose search_goal = goal;
    const double goal_clearance_required = (use_smac_ && smac_) ? smac_->minimumClearance() : 0.0;
    if (goal_clearance_required > 0.0) {
        const unsigned char requested_goal_cost = query->value(mx_goal, my_goal);
        // SMAC samples ESDF at the goal cell center. Use that same position and
        // float comparison here; querying the original pose can approve a cell
        // that SMAC immediately rejects, especially near an ESDF grid boundary.
        double goal_cell_x = 0.0;
        double goal_cell_y = 0.0;
        query->mapToWorld(mx_goal, my_goal, goal_cell_x, goal_cell_y);
        const auto requested_goal_field = query->query({goal_cell_x, goal_cell_y, 0.0});
        const bool requested_goal_ok = smacTraversableCost(requested_goal_cost, allow_unknown_) &&
                                       requested_goal_field.ok &&
                                       std::isfinite(requested_goal_field.distance) &&
                                       static_cast<float>(requested_goal_field.distance) >=
                                           static_cast<float>(goal_clearance_required);
        if (!requested_goal_ok) {
            geometry_msgs::msg::Pose line_approach;
            double line_shorten = std::numeric_limits<double>::infinity();
            const bool line_ok = findGoalApproach(query, start, goal, goal_clearance_required,
                allow_unknown_, goal_approach_max_shorten_, line_approach, line_shorten);
            geometry_msgs::msg::Pose radial_approach;
            double radial_shorten = std::numeric_limits<double>::infinity();
            bool radial_used = false;
            const bool radial_ok =
                findGoalEjection(query, start, goal, goal_clearance_required, allow_unknown_,
                    goal_approach_max_shorten_, radial_approach, radial_shorten, radial_used);
            // Prefer the closer safe endpoint. The line approach preserves the
            // requested direction; radial ejection is the fallback for goals inside
            // a wall or behind a blocked strip.
            const bool use_radial =
                radial_used && radial_ok && (!line_ok || radial_shorten < line_shorten);
            const bool have_approach = use_radial || line_ok;
            if (have_approach) {
                const geometry_msgs::msg::Pose& approach =
                    use_radial ? radial_approach : line_approach;
                const double shorten_distance = use_radial ? radial_shorten : line_shorten;
                unsigned int ax = 0U;
                unsigned int ay = 0U;
                if (query->worldToMap(approach.position.x, approach.position.y, ax, ay)) {
                    search_goal = approach;
                    mx_goal = ax;
                    my_goal = ay;
                    goal_shifted = true;
                    RCLCPP_WARN(logger_,
                        "[MincoPlanner] %s requested goal (%.2f,%.2f) cost=%u(%s) "
                        "clearance=%.3f "
                        "is not traversable at %.3f m; using %s point (%.2f,%.2f), %.2f "
                        "m from goal.",
                        failure_source.c_str(), goal.position.x, goal.position.y,
                        static_cast<unsigned int>(requested_goal_cost),
                        cellCostLabel(requested_goal_cost),
                        requested_goal_field.ok ? requested_goal_field.distance
                                                : std::numeric_limits<double>::quiet_NaN(),
                        goal_clearance_required, use_radial ? "ejected" : "approach",
                        search_goal.position.x, search_goal.position.y, shorten_distance);
                }
            }
        }
    }

    unsigned int nx = query->sizeX();
    unsigned int ny = query->sizeY();
    const unsigned char start_cost = query->value(mx_start, my_start);
    const unsigned char goal_cost = query->value(mx_goal, my_goal);
    RCLCPP_INFO(logger_,
        "[MincoPlanner] %s global search input: planner=%s frame=%s "
        "map=%ux%u origin=(%.3f,%.3f) "
        "res=%.3f tolerance=%.3f allow_unknown=%s "
        "start_world=(%.3f,%.3f) start_cell=(%u,%u)->(%u,%u) "
        "start_cost=%u(%s) goal_world=(%.3f,%.3f) goal_cell=(%u,%u) "
        "goal_cost=%u(%s)",
        failure_source.c_str(), (use_smac_ && smac_) ? "SMAC2D" : "Astar", output_frame.c_str(), nx,
        ny, query->originX(), query->originY(), query->resolution(), tolerance_,
        allow_unknown_ ? "true" : "false", start.position.x, start.position.y, raw_mx_start,
        raw_my_start, mx_start, my_start, static_cast<unsigned int>(start_cost),
        cellCostLabel(start_cost), search_goal.position.x, search_goal.position.y, mx_goal, my_goal,
        static_cast<unsigned int>(goal_cost), cellCostLabel(goal_cost));

    mas2027_nav_executor::GridPath cells;
    bool found = false;
    if (smac_) {
        smac_->setMap(query);
        smac_->setESDFQuery(query);
        found = smac_->createPath(mx_start, my_start, mx_goal, my_goal, cells, cancel_checker);
    } else if (astar_) {
        found = astar_->createPath(*query, {mx_start, my_start}, {mx_goal, my_goal}, allow_unknown_,
            cells, cancel_checker);
    }
    if (cancel_checker && cancel_checker())
        return false;
    if (!found || cells.size() < 2) {
        RCLCPP_WARN(logger_, "%s %s failed to find a path", failure_source.c_str(),
            smac_ ? "SMAC 2D" : "Astar");
        if (raw_mx_start != mx_start || raw_my_start != my_start)
            logCellDiagnostics(logger_, query, failure_source, "start(raw-before-projection)",
                raw_mx_start, raw_my_start, allow_unknown_, start_clearance_required);
        logCellDiagnostics(logger_, query, failure_source, "start(used)", mx_start, my_start,
            allow_unknown_, start_clearance_required);
        logCellDiagnostics(logger_, query, failure_source, "goal", mx_goal, my_goal, allow_unknown_,
            goal_clearance_required);
        return false;
    }

    path.reserve(cells.size());
    for (const auto& cell : cells) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = header;
        query->mapToWorld(cell.x, cell.y, pose.pose.position.x, pose.pose.position.y);
        pose.pose.orientation.w = 1.0;
        path.push_back(pose);
    }
    path.back().pose = search_goal;
    last_goal_shifted_ = goal_shifted;
    return true;
}

} // namespace minco_planner
