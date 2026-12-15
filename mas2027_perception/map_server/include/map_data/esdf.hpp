#pragma once

#include <cstdint>
#include <mutex>
#include <vector>

#include "map_data/grid_geometry_2d.hpp"

namespace map_data {

class ESDF {
public:
    ESDF() = default;
    ~ESDF() = default;

    // mask: 0 = obstacle, 1 = free. Distances are signed meters.
    void build_esdf(const map_data::GridGeometry2D& geometry, const std::vector<uint8_t>& mask);

    map_data::GridGeometry2D geometry() const;
    std::vector<double> distances() const;

private:
    // Internal EDT output is squared distance in grid cells.
    static void computeEDT2D(
        int width, int height, const std::vector<uint8_t>& mask, std::vector<double>& dist_sq_out);

    static constexpr double kFarDistance = 10.0;
    mutable std::mutex mutex_;
    map_data::GridGeometry2D geometry_;
    std::vector<double> dist_m_;
};

} // namespace map_data
