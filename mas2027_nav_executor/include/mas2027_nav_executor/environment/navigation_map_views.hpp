#pragma once

#include <memory>
#include <optional>
#include <Eigen/Geometry>
#include "mas2027_nav_executor/environment/grid_map_query.hpp"

namespace mas2027_nav_executor {

struct PlannerObstacleView {
    // Fixed local geometry: prior constraints and unknown coverage.
    nav_grid::QueryPtr hard_cost;
};

struct FollowerObstacleView {
    nav_grid::QueryPtr hard_route_cost;
    nav_grid::QueryPtr soft_current_cost;
};

struct NavigationMapViews {
    PlannerObstacleView planner;
    FollowerObstacleView follower;
};

// Prepare immutable, cell-center-aligned grids before dispatching any business module.
// The transform maps the local/planning frame into the native prior-map frame.
// Source timestamps are retained; missing required data produces empty views.
NavigationMapViews prepareNavigationMapViews(const nav_grid::GridPtr& local,
    const nav_grid::QueryPtr& prior, const std::optional<Eigen::Isometry2d>& planning_to_prior);

} // namespace mas2027_nav_executor
