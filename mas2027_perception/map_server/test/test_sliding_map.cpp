#include "map_data/local_map/slidmap.hpp"

#include <algorithm>
#include <limits>
#include <optional>
#include <stdexcept>

#include <gtest/gtest.h>

namespace {
using map_data::Vec3f;
using map_data::Vec3i;

class SlidingMapProbe final : public map_data::SlidingMap {
public:
    explicit SlidingMapProbe(const Vec3i& half_map_size_i = Vec3i(2, 3, 1),
        const Vec3f& origin = Vec3f::Zero(), double resolution = 1.0) {
        initSlidingMap(half_map_size_i, resolution, 0.0, origin);
        cells.resize(SlidMap_Config.map_vox_num);
    }

    using SlidingMap::getHashIndexFromGlobalIndex;
    using SlidingMap::getHashIndexFromPos;
    using SlidingMap::globalIndexToPos;
    using SlidingMap::hashIdToGlobalIndex;
    using SlidingMap::hashIdToPos;
    using SlidingMap::posToGlobalIndex;

    Vec3i lower() const { return local_map_bound_min_i_; }
    Vec3i upper() const { return local_map_bound_max_i_; }
    Vec3f lowerCenter() const { return local_map_bound_min_d_; }
    Vec3i sizeCells() const { return SlidMap_Config.map_size_i; }
    Vec3i halfSizeCells() const { return SlidMap_Config.half_map_size_i; }
    Vec3f sizeMeters() const {
        return SlidMap_Config.map_size_i.cast<double>() * SlidMap_Config.resolution;
    }

    template <typename Action> void forEachCell(Action action) const {
        for (int x = 0; x < SlidMap_Config.map_size_i.x(); ++x)
            for (int y = 0; y < SlidMap_Config.map_size_i.y(); ++y)
                for (int z = 0; z < SlidMap_Config.map_size_i.z(); ++z)
                    action((local_map_bound_min_i_ + Vec3i(x, y, z)).eval());
    }

    void markAllObserved() {
        forEachCell([&](const Vec3i& index) {
            cells[getHashIndexFromGlobalIndex(index)] = index;
        });
    }

    std::vector<std::optional<Vec3i>> cells;
    int full_resets{0};

private:
    void resetCell(const int& hash_id) override { cells[hash_id].reset(); }
    void resetLocalMap() override {
        ++full_resets;
        std::fill(cells.begin(), cells.end(), std::nullopt);
    }
};

TEST(SlidingMap, InitializesBoundsBeforeFirstSlide) {
    SlidingMapProbe map(Vec3i(2, 3, 1), Vec3f(-3.4, 4.2, 1.7));
    EXPECT_TRUE((map.lower().array() == Vec3i(-6, 1, 0).array()).all());
    EXPECT_TRUE((map.upper().array() == Vec3i(-2, 7, 2).array()).all());
    EXPECT_TRUE(map.lowerCenter().isApprox(Vec3f(-5.5, 1.5, 0.5)));
    EXPECT_TRUE(map.insideLocalMap(Vec3i(-4, 4, 1)));
    EXPECT_FALSE(map.insideLocalMap(Vec3i(-7, 4, 1)));
    EXPECT_EQ(map.full_resets, 0);
}

TEST(SlidingMap, CornerCoordinatesAndHashesRoundTripWithNegativeIndices) {
    SlidingMapProbe map(Vec3i(2, 3, 1), Vec3f(-8.25, -10.25, -3.25));
    Vec3i index;
    map.posToGlobalIndex(Vec3f(-0.2, 0.4, -1.01), index);
    EXPECT_TRUE((index.array() == Vec3i(-1, 0, -2).array()).all());

    map.forEachCell([&](const Vec3i& global) {
        const int slot = map.getHashIndexFromGlobalIndex(global);
        Vec3i recovered;
        map.hashIdToGlobalIndex(slot, recovered);
        EXPECT_TRUE((recovered.array() == global.array()).all());
        Vec3f position;
        map.hashIdToPos(slot, position);
        EXPECT_TRUE(position.isApprox(global.cast<double>() + Vec3f::Constant(0.5)));
        EXPECT_EQ(map.getHashIndexFromPos(position), slot);
    });
}

TEST(SlidingMap, PreservesOverlapAndResetsNewCellsInBothDirectionsAndMultipleAxes) {
    SlidingMapProbe map;
    const std::vector<Vec3f> positions{
        {1.25, 0.25, 0.25}, {-1.75, 2.25, 0.25}, {-2.75, -1.75, -0.75},
        {-2.75, -1.75, 0.25}, {-1.75, -0.75, 1.25}};
    for (const auto& position : positions) {
        map.markAllObserved();
        const Vec3i old_min = map.lower();
        const Vec3i old_max = map.upper();
        map.mapSliding(position);
        map.forEachCell([&](const Vec3i& global) {
            const auto& cell = map.cells[map.getHashIndexFromGlobalIndex(global)];
            const bool overlap = (global.array() >= old_min.array()).all() &&
                                 (global.array() <= old_max.array()).all();
            EXPECT_EQ(cell.has_value(), overlap);
            if (cell)
                EXPECT_TRUE((cell->array() == global.array()).all());
        });
    }
}

TEST(SlidingMap, ExactWindowWidthAndLargerJumpsResetAllCells) {
    SlidingMapProbe map;
    for (const double x : {5.0, 0.0, 20.0}) {
        map.markAllObserved();
        const int previous_resets = map.full_resets;
        map.mapSliding(Vec3f(x, 0.0, 0.0));
        EXPECT_EQ(map.full_resets, previous_resets + 1);
        for (const auto& cell : map.cells)
            EXPECT_FALSE(cell.has_value());
    }
}

TEST(SlidingMap, AZeroHalfMapSizeCreatesASingleCellWindow) {
    SlidingMapProbe map(Vec3i::Zero());
    ASSERT_EQ(map.cells.size(), 1U);
    map.markAllObserved();
    map.mapSliding(Vec3f(-1.1, 2.1, 3.1));
    EXPECT_TRUE(map.insideLocalMap(Vec3i(-2, 2, 3)));
    EXPECT_FALSE(map.cells[0].has_value());
}

TEST(SlidingMap, RejectsInvalidConfigurationAndRepeatedInitialization) {
    EXPECT_THROW(SlidingMapProbe(Vec3i(-1, 1, 1)), std::invalid_argument);
    EXPECT_THROW(SlidingMapProbe(Vec3i(50000, 50000, 50000)), std::overflow_error);
    EXPECT_THROW(SlidingMapProbe(Vec3i(1, 1, 1),
                     Vec3f(std::numeric_limits<double>::infinity(), 0.0, 0.0)),
        std::invalid_argument);
    EXPECT_THROW(SlidingMapProbe(Vec3i(1, 1, 1), Vec3f::Zero(), 0.0),
        std::invalid_argument);
    EXPECT_THROW(SlidingMapProbe(Vec3i(std::numeric_limits<int>::max(), 1, 1)),
        std::overflow_error);
    EXPECT_THROW(SlidingMapProbe(Vec3i(1, 1, 1), Vec3f::Zero(),
                     std::numeric_limits<double>::max()),
        std::overflow_error);
    SlidingMapProbe map;
    EXPECT_THROW(map.initSlidingMap(Vec3i(1, 1, 1), 0.0, 0.0, Vec3f::Zero()),
        std::runtime_error);
}

TEST(SlidingMap, RejectsUnrepresentablePositionsBeforeClearingVoxels) {
    SlidingMapProbe map;
    map.markAllObserved();
    EXPECT_THROW(map.mapSliding(Vec3f(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0)),
        std::out_of_range);
    EXPECT_THROW(map.mapSliding(Vec3f(std::numeric_limits<int>::max(), 0.0, 0.0)),
        std::out_of_range);
    EXPECT_EQ(map.full_resets, 0);
    for (const auto& cell : map.cells)
        EXPECT_TRUE(cell.has_value());
}

TEST(SlidingMap, LargeCoordinateDifferencesDoNotOverflowTheShift) {
    SlidingMapProbe map(Vec3i(2, 3, 1),
        Vec3f(double(std::numeric_limits<int>::min()) + 2.0, 0.0, 0.0));
    map.markAllObserved();
    map.mapSliding(Vec3f(double(std::numeric_limits<int>::max()) - 2.0, 0.0, 0.0));
    EXPECT_EQ(map.full_resets, 1);
    for (const auto& cell : map.cells)
        EXPECT_FALSE(cell.has_value());
}

TEST(SlidingMap, InitializesFromHalfMapSizeInCells) {
    SlidingMapProbe map(Vec3i(2, 1, 0), Vec3f::Zero(), 0.2);
    EXPECT_TRUE((map.halfSizeCells().array() == Vec3i(2, 1, 0).array()).all());
    EXPECT_TRUE((map.sizeCells().array() == Vec3i(5, 3, 1).array()).all());
    EXPECT_TRUE(map.sizeMeters().isApprox(Vec3f(1.0, 0.6, 0.2)));
    EXPECT_EQ(map.cells.size(), 15U);
}

} // namespace
