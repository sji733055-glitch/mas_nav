#include "mas2027_nav_executor/environment/grid_map_query.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace nav_grid {
GridMapQuery::GridMapQuery(GridMap::ConstSharedPtr grid) : grid_(std::move(grid)) {
    if (!grid_ || grid_->header.frame_id.empty() || grid_->revision == 0 ||
        grid_->header.stamp.sec < 0 || grid_->header.stamp.nanosec >= 1000000000 || sizeX() < 2 ||
        sizeY() < 2 || uint64_t(sizeX()) * sizeY() > 20000000 || !std::isfinite(resolution()) ||
        resolution() <= 0 || !std::isfinite(originX()) || !std::isfinite(originY()) ||
        !std::isfinite(originX() + sizeX() * resolution()) ||
        !std::isfinite(originY() + sizeY() * resolution()) || !std::isfinite(grid_->origin_theta) ||
        std::abs(grid_->origin_theta) > 1e-9)
        throw std::invalid_argument("invalid GridMap header or geometry");
    const size_t n = sizeX() * sizeY();
    if (grid_->occupancy.size() != n || grid_->esdf_m.size() != n ||
        (!grid_->terrain_labels.empty() && grid_->terrain_labels.size() != n))
        throw std::invalid_argument("incomplete GridMap arrays");
    costs_.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const auto cell = grid_->occupancy[i];
        const double distance = grid_->esdf_m[i];
        if ((cell != -1 && cell != 0 && cell != 100) || !std::isfinite(distance) ||
            (cell == 100 && distance > 0.0) || (cell == 0 && distance < 0.0))
            throw std::invalid_argument("invalid occupancy or ESDF");
        costs_.push_back(cell == 0 ? 0 : cell == 100 ? 254 : 255);
    }
}

double GridMapQuery::snapshotStampSeconds() const {
    const auto& stamp = grid_->header.stamp;
    return stamp.sec + stamp.nanosec * 1e-9;
}

bool GridMapQuery::worldToMap(double x, double y, unsigned& mx, unsigned& my) const {
    const double gx = (x - originX()) / resolution();
    const double gy = (y - originY()) / resolution();
    if (!(gx >= 0 && gx < sizeX() && gy >= 0 && gy < sizeY()))
        return false;
    mx = static_cast<unsigned>(gx);
    my = static_cast<unsigned>(gy);
    return true;
}

void GridMapQuery::mapToWorld(unsigned mx, unsigned my, double& x, double& y) const {
    x = originX() + (mx + 0.5) * resolution();
    y = originY() + (my + 0.5) * resolution();
}

QueryResult GridMapQuery::query(const Eigen::Vector3d& p) const {
    QueryResult out;
    out.revision = grid_->revision;
    unsigned mx, my;
    if (!p.allFinite() || !worldToMap(p.x(), p.y(), mx, my)) {
        out.status = p.allFinite() ? QueryStatus::OUT_OF_MAP : QueryStatus::NONFINITE_INPUT;
        return out;
    }
    // ESDF samples are at cell centres. Clamp the outer half cell, never extrapolate.
    const double x = (p.x() - originX()) / resolution() - 0.5;
    const double y = (p.y() - originY()) / resolution() - 0.5;
    const unsigned ix = std::clamp(x, 0., sizeX() - 2.);
    const unsigned iy = std::clamp(y, 0., sizeY() - 2.);
    const double u = std::clamp(x - ix, 0., 1.);
    const double v = std::clamp(y - iy, 0., 1.);
    const auto& d = grid_->esdf_m;
    const size_t i = iy * sizeX() + ix, j = i + sizeX();
    const double lo = (1 - u) * d[i] + u * d[i + 1], hi = (1 - u) * d[j] + u * d[j + 1];
    out.distance = (1 - v) * lo + v * hi;
    if (x >= 0 && x <= sizeX() - 1)
        out.gradient.x() = ((1 - v) * (d[i + 1] - d[i]) + v * (d[j + 1] - d[j])) / resolution();
    if (y >= 0 && y <= sizeY() - 1)
        out.gradient.y() = (hi - lo) / resolution();
    out.ok = std::isfinite(out.distance) && out.gradient.allFinite();
    if (out.ok)
        out.status = QueryStatus::OK;
    return out;
}
} // namespace nav_grid
