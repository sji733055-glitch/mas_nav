#include "map_data/grid_geometry_2d.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

namespace {
using map_data::GridGeometry2D;

TEST(GridGeometry2D, DefaultGeometryHasNoCells) {
    const GridGeometry2D geometry;
    EXPECT_FALSE(geometry.isValid());
    EXPECT_EQ(geometry.cellCount(), 0U);
    EXPECT_FALSE(geometry.contains(0, 0));
    int x = 7, y = 8;
    EXPECT_FALSE(geometry.worldToCell(0.0, 0.0, x, y));
    EXPECT_EQ(x, 7);
    EXPECT_EQ(y, 8);
    EXPECT_THROW(geometry.cellCenter(0, 0), std::out_of_range);
}

TEST(GridGeometry2D, RejectsInvalidDimensionsResolutionAndOrigin) {
    EXPECT_THROW(GridGeometry2D(0, 3, 0.1), std::invalid_argument);
    EXPECT_THROW(GridGeometry2D(3, -1, 0.1), std::invalid_argument);
    for (double value : {0.0, -0.1, std::numeric_limits<double>::infinity(),
             std::numeric_limits<double>::quiet_NaN()}) {
        EXPECT_THROW(GridGeometry2D(3, 3, value), std::invalid_argument);
    }
    for (double value : {std::numeric_limits<double>::infinity(),
             std::numeric_limits<double>::quiet_NaN()}) {
        EXPECT_THROW(GridGeometry2D(3, 3, 0.1, value, 0.0), std::invalid_argument);
        EXPECT_THROW(GridGeometry2D(3, 3, 0.1, 0.0, value), std::invalid_argument);
    }
}

TEST(GridGeometry2D, CellCentersRoundTripWithANegativeOrigin) {
    const GridGeometry2D geometry(7, 4, 0.05, -5.2370148, -7.8741794);
    ASSERT_TRUE(geometry.isValid());
    EXPECT_EQ(geometry.cellCount(), 28U);
    for (int y = 0; y < geometry.height(); ++y) {
        for (int x = 0; x < geometry.width(); ++x) {
            const auto center = geometry.cellCenter(x, y);
            EXPECT_NEAR(center[0], -5.2370148 + (x + 0.5) * 0.05, 1e-12);
            EXPECT_NEAR(center[1], -7.8741794 + (y + 0.5) * 0.05, 1e-12);
            int actual_x = -1, actual_y = -1;
            ASSERT_TRUE(geometry.worldToCell(center[0], center[1], actual_x, actual_y));
            EXPECT_EQ(actual_x, x);
            EXPECT_EQ(actual_y, y);
        }
    }
}

TEST(GridGeometry2D, WorldBoundsAreHalfOpenAndUseContainingCells) {
    const GridGeometry2D geometry(4, 3, 0.5, -1.0, 2.0);
    int x = -1, y = -1;
    EXPECT_TRUE(geometry.worldToCell(-1.0, 2.0, x, y));
    EXPECT_EQ(x, 0);
    EXPECT_EQ(y, 0);
    EXPECT_TRUE(geometry.worldToCell(-0.5, 2.5, x, y));
    EXPECT_EQ(x, 1);
    EXPECT_EQ(y, 1);
    EXPECT_TRUE(geometry.worldToCell(0.99, 3.49, x, y));
    EXPECT_EQ(x, 3);
    EXPECT_EQ(y, 2);
    EXPECT_FALSE(geometry.worldToCell(1.0, 2.0, x, y));
    EXPECT_FALSE(geometry.worldToCell(-1.0, 3.5, x, y));
    EXPECT_FALSE(geometry.worldToCell(-1.0001, 2.0, x, y));
    EXPECT_FALSE(geometry.worldToCell(-1.0, 1.9999, x, y));
    EXPECT_EQ(x, 3);
    EXPECT_EQ(y, 2);
}

TEST(GridGeometry2D, RejectsNonfiniteAndDistantWorldCoordinates) {
    const GridGeometry2D geometry(4, 3, 0.5);
    int x = 5, y = 6;
    for (double value : {std::numeric_limits<double>::infinity(),
             std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::max()}) {
        EXPECT_FALSE(geometry.worldToCell(value, 0.0, x, y));
        EXPECT_FALSE(geometry.worldToCell(0.0, value, x, y));
    }
    EXPECT_EQ(x, 5);
    EXPECT_EQ(y, 6);
}

TEST(GridGeometry2D, LinearIndexIsRowMajorAndChecksBounds) {
    const GridGeometry2D geometry(4, 3, 0.5);
    EXPECT_EQ(geometry.linearIndex(0, 0), 0U);
    EXPECT_EQ(geometry.linearIndex(2, 1), 6U);
    EXPECT_EQ(geometry.linearIndex(3, 2), 11U);
    for (const auto cell : {std::array<int, 2>{-1, 0}, {0, -1}, {4, 0}, {0, 3}}) {
        EXPECT_FALSE(geometry.contains(cell[0], cell[1]));
        EXPECT_THROW(geometry.linearIndex(cell[0], cell[1]), std::out_of_range);
        EXPECT_THROW(geometry.cellCenter(cell[0], cell[1]), std::out_of_range);
    }
}

TEST(GridGeometry2D, MatchingIncludesResolutionOriginAndDimensions) {
    const GridGeometry2D geometry(4, 3, 0.5, -1.0, 2.0);
    EXPECT_TRUE(geometry.matches(geometry));
    EXPECT_TRUE(geometry.matches(GridGeometry2D(4, 3, 0.5, -1.0 + 1e-10, 2.0)));
    EXPECT_FALSE(geometry.matches(GridGeometry2D(5, 3, 0.5, -1.0, 2.0)));
    EXPECT_FALSE(geometry.matches(GridGeometry2D(4, 3, 0.25, -1.0, 2.0)));
    EXPECT_FALSE(geometry.matches(GridGeometry2D(4, 3, 0.5, -0.5, 2.0)));
    EXPECT_FALSE(geometry.matches(GridGeometry2D{}));
    EXPECT_FALSE(geometry.matches(geometry, -1.0));
    EXPECT_FALSE(geometry.matches(geometry, std::numeric_limits<double>::quiet_NaN()));
}

} // namespace
