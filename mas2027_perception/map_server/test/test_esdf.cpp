#include "map_data/esdf.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

namespace {
using map_data::ESDF;
using map_data::GridGeometry2D;

TEST(ESDF, UnbuiltFieldHasNoGeometryOrDistances) {
    const ESDF field;
    EXPECT_FALSE(field.geometry().isValid());
    EXPECT_TRUE(field.distances().empty());
}

TEST(ESDF, SignedDistanceMatchesNearestOppositeCellForAllThreeByThreeMasks) {
    const GridGeometry2D geometry(3, 3, 0.2, -1.0, 2.0);
    ESDF field;
    for (unsigned pattern = 0; pattern < 512; ++pattern) {
        std::vector<uint8_t> mask(geometry.cellCount());
        for (std::size_t i = 0; i < mask.size(); ++i)
            mask[i] = static_cast<uint8_t>((pattern >> i) & 1U);
        field.build_esdf(geometry, mask);
        const auto distances = field.distances();
        ASSERT_EQ(distances.size(), mask.size());
        for (int y = 0; y < geometry.height(); ++y) {
            for (int x = 0; x < geometry.width(); ++x) {
                const auto index = geometry.linearIndex(x, y);
                double nearest = std::numeric_limits<double>::infinity();
                for (int other_y = 0; other_y < geometry.height(); ++other_y) {
                    for (int other_x = 0; other_x < geometry.width(); ++other_x) {
                        if (mask[geometry.linearIndex(other_x, other_y)] != mask[index])
                            nearest = std::min(nearest,
                                std::hypot(x - other_x, y - other_y) * geometry.resolution());
                    }
                }
                if (!std::isfinite(nearest))
                    nearest = 10.0;
                const double expected = mask[index] == 1U ? nearest : -nearest;
                EXPECT_NEAR(distances[index], expected, 1e-12)
                    << "pattern=" << pattern << ", cell=(" << x << ',' << y << ')';
            }
        }
    }
}

TEST(ESDF, PreservesFullSignedDistanceRange) {
    const GridGeometry2D geometry(81, 1, 0.25);
    std::vector<uint8_t> mask(geometry.cellCount(), 1U);
    mask.front() = 0U;
    ESDF field;
    field.build_esdf(geometry, mask);
    auto distances = field.distances();
    EXPECT_DOUBLE_EQ(distances.front(), -0.25);
    EXPECT_DOUBLE_EQ(distances.back(), 20.0);

    std::fill(mask.begin(), mask.end(), 0U);
    mask.front() = 1U;
    field.build_esdf(geometry, mask);
    distances = field.distances();
    EXPECT_DOUBLE_EQ(distances.front(), 0.25);
    EXPECT_DOUBLE_EQ(distances.back(), -20.0);
}

TEST(ESDF, InvalidBuildLeavesPreviousFieldIntact) {
    const GridGeometry2D geometry(3, 3, 0.5, -2.0, 4.0);
    const std::vector<uint8_t> mask(geometry.cellCount(), 1U);
    ESDF field;
    field.build_esdf(geometry, mask);
    const auto distances = field.distances();
    EXPECT_THROW(field.build_esdf(GridGeometry2D{}, mask), std::invalid_argument);
    EXPECT_THROW(field.build_esdf(geometry, std::vector<uint8_t>(8, 1U)), std::invalid_argument);
    EXPECT_TRUE(field.geometry().matches(geometry));
    EXPECT_EQ(field.distances(), distances);
}

TEST(ESDF, RebuildReplacesGeometryAndDistanceStorage) {
    ESDF field;
    const GridGeometry2D first(3, 3, 0.1);
    field.build_esdf(first, std::vector<uint8_t>(first.cellCount(), 0U));
    EXPECT_EQ(field.distances(), std::vector<double>(9, -10.0));

    const GridGeometry2D second(5, 2, 0.25, -3.0, 7.0);
    field.build_esdf(second, std::vector<uint8_t>(second.cellCount(), 1U));
    EXPECT_TRUE(field.geometry().matches(second));
    EXPECT_EQ(field.distances(), std::vector<double>(10, 10.0));
}

} // namespace
