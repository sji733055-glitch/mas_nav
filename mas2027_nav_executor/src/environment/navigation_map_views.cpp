#include "mas2027_nav_executor/environment/navigation_map_views.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace mas2027_nav_executor {
NavigationMapViews prepareNavigationMapViews(const nav_grid::GridPtr& local_query,
    const nav_grid::QueryPtr& prior, const std::optional<Eigen::Isometry2d>& planning_to_prior) {
    NavigationMapViews result;
    if (!local_query || !prior || !planning_to_prior || !planning_to_prior->matrix().allFinite())
        return result;
    const auto* local = &local_query->grid();
    auto hard = std::make_shared<nav_grid::GridMap>(*local);
    auto soft = std::make_shared<nav_grid::GridMap>(*local);
    cv::Mat free(local->height, local->width, CV_8UC1);
    // A cell covers an area. Subtract its circumradius when projecting a native
    // distance field so a coarser/rotated target grid cannot erase a thin wall.
    const double raster_margin = std::sqrt(0.5) * local->resolution;
    for (unsigned y = 0; y < local->height; ++y) {
        for (unsigned x = 0; x < local->width; ++x) {
            const size_t i = static_cast<size_t>(y) * local->width + x;
            const Eigen::Vector2d p(local->origin_x + (x + 0.5) * local->resolution,
                local->origin_y + (y + 0.5) * local->resolution);
            const Eigen::Vector2d native = *planning_to_prior * p;
            const auto sample = prior->query({native.x(), native.y(), 0});
            unsigned int mx = 0, my = 0;
            const bool known = local->occupancy[i] != -1;
            const bool valid = sample.ok && std::isfinite(sample.distance) &&
                               prior->worldToMap(native.x(), native.y(), mx, my);
            const double clearance = valid ? sample.distance - raster_margin : -1.0;
            const bool occupied = !known || !valid || !prior->isFree(mx, my) || clearance <= 0;
            hard->occupancy[i] = !known ? -1 : occupied ? 100 : 0;
            hard->esdf_m[i] = occupied ? std::min(-0.5 * local->resolution, clearance) : clearance;
            free.at<uint8_t>(y, x) = known ? 255 : 0;
        }
    }
    // Unknown coverage is a hard constraint in addition to native prior distance.
    // Do not distance-transform the already expanded prior mask a second time.
    cv::Mat occupied, positive, negative;
    cv::bitwise_not(free, occupied);
    cv::distanceTransform(free, positive, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    cv::distanceTransform(occupied, negative, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    for (unsigned y = 0; y < local->height; ++y) {
        for (unsigned x = 0; x < local->width; ++x) {
            const size_t i = static_cast<size_t>(y) * local->width + x;
            const double coverage =
                hard->occupancy[i] == 0
                    ? positive.at<float>(y, x) * local->resolution - raster_margin
                    : -negative.at<float>(y, x) * local->resolution;
            hard->esdf_m[i] = std::clamp(std::min(hard->esdf_m[i], coverage), -1.0, 3.0);
            if (hard->occupancy[i] != 0)
                soft->occupancy[i] = hard->occupancy[i];
            soft->esdf_m[i] = std::min(hard->esdf_m[i], local->esdf_m[i]);
        }
    }
    auto hard_query = std::make_shared<nav_grid::GridMapQuery>(std::move(hard));
    result.planner.hard_cost = hard_query;
    result.follower = {hard_query, std::make_shared<nav_grid::GridMapQuery>(std::move(soft))};
    return result;
}
} // namespace mas2027_nav_executor
