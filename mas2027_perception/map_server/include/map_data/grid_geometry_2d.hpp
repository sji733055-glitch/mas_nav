#pragma once

#include <array>
#include <cstddef>

namespace map_data {

// Axis-aligned grid geometry. The origin is the lower grid boundary in meters;
// cells are stored row-major at y * width + x, and samples lie at cell centers.
class GridGeometry2D {
public:
    GridGeometry2D() = default;
    GridGeometry2D(
        int width, int height, double resolution, double origin_x = 0.0, double origin_y = 0.0);

    bool isValid() const noexcept;
    int width() const noexcept {
        return width_;
    }
    int height() const noexcept {
        return height_;
    }
    double resolution() const noexcept {
        return resolution_;
    }
    double originX() const noexcept {
        return origin_x_;
    }
    double originY() const noexcept {
        return origin_y_;
    }
    std::size_t cellCount() const noexcept;

    bool contains(int x, int y) const noexcept;
    // Throws std::out_of_range for a cell outside the grid.
    std::size_t linearIndex(int x, int y) const;
    std::array<double, 2> cellCenter(int x, int y) const;
    // Bounds are half-open. On failure, x and y are left unchanged.
    bool worldToCell(double wx, double wy, int& x, int& y) const noexcept;
    bool matches(const GridGeometry2D& other, double tolerance = 1e-9) const noexcept;

private:
    int width_{0};
    int height_{0};
    double resolution_{0.0};
    double origin_x_{0.0};
    double origin_y_{0.0};
};

} // namespace map_data
