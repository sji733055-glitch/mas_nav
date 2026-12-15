#include "map_data/grid_geometry_2d.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace map_data {

GridGeometry2D::GridGeometry2D(
    int width, int height, double resolution, double origin_x, double origin_y)
    : width_(width), height_(height), resolution_(resolution), origin_x_(origin_x),
      origin_y_(origin_y) {
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("map dimensions must be positive");
    if (!std::isfinite(resolution) || resolution <= 0.0)
        throw std::invalid_argument("map resolution must be finite and positive");
    if (!std::isfinite(origin_x) || !std::isfinite(origin_y))
        throw std::invalid_argument("map origin must be finite");
    if (static_cast<std::size_t>(width) >
        std::numeric_limits<std::size_t>::max() / static_cast<std::size_t>(height))
        throw std::overflow_error("map cell count exceeds the supported range");
}

bool GridGeometry2D::isValid() const noexcept {
    // Explicit construction validates all fields; only the default geometry is empty.
    return width_ > 0 && height_ > 0;
}

std::size_t GridGeometry2D::cellCount() const noexcept {
    return static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
}

bool GridGeometry2D::contains(int x, int y) const noexcept {
    return x >= 0 && y >= 0 && x < width_ && y < height_;
}

std::size_t GridGeometry2D::linearIndex(int x, int y) const {
    if (!contains(x, y))
        throw std::out_of_range("cell is outside the map");
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(x);
}

std::array<double, 2> GridGeometry2D::cellCenter(int x, int y) const {
    if (!contains(x, y))
        throw std::out_of_range("cell is outside the map");
    return {origin_x_ + (static_cast<double>(x) + 0.5) * resolution_,
        origin_y_ + (static_cast<double>(y) + 0.5) * resolution_};
}

bool GridGeometry2D::worldToCell(double wx, double wy, int& x, int& y) const noexcept {
    if (!isValid() || !std::isfinite(wx) || !std::isfinite(wy))
        return false;
    const double gx = (wx - origin_x_) / resolution_;
    const double gy = (wy - origin_y_) / resolution_;
    // Test in floating point before conversion to avoid overflow for distant points.
    if (!(gx >= 0.0 && gy >= 0.0 && gx < width_ && gy < height_))
        return false;
    x = static_cast<int>(std::floor(gx));
    y = static_cast<int>(std::floor(gy));
    return true;
}

bool GridGeometry2D::matches(const GridGeometry2D& other, double tolerance) const noexcept {
    return isValid() && other.isValid() && std::isfinite(tolerance) && tolerance >= 0.0 &&
           width_ == other.width_ && height_ == other.height_ &&
           std::abs(resolution_ - other.resolution_) <= tolerance &&
           std::hypot(origin_x_ - other.origin_x_, origin_y_ - other.origin_y_) <= tolerance;
}

} // namespace map_server::map_data
