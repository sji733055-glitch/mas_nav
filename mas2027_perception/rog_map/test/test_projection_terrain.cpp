#include <gtest/gtest.h>

#include <rog_map/projection_layer.hpp>
#include <rog_map/body_return_filter.hpp>

#include <cmath>
#include <limits>

namespace {
constexpr int kSize = 9;
constexpr int kCenter = 4 * kSize + 4;
constexpr double kResolution = 0.05;

rog_map::ProjectionLayerConfig config() {
    rog_map::ProjectionLayerConfig value;
    value.hysteresis_en = false;
    value.mask_filter_en = false;
    return value;
}

rog_map::ColumnStats column(int low, int high, int occupied, int observed = 20) {
    rog_map::ColumnStats value;
    value.observed_count = observed;
    value.occupied_count = occupied;
    value.occupied_z_index_min = low;
    value.occupied_z_index_max = high;
    value.occupied_z_min_abs = low * kResolution;
    value.occupied_z_max_abs = high * kResolution;
    return value;
}

void update(rog_map::ProjectionLayer& layer, const rog_map::ProjectionLayerConfig& cfg,
    const rog_map::ColumnStats& stats, double now = 1.0) {
    layer.updateFull(kSize, kSize, kResolution, Eigen::Vector2d::Zero(), now, cfg,
        [stats](int, int) { return stats; });
}

TEST(ProjectionColumn, RestoresUnknownFreeThinWallTunnelAndAmbiguousRules) {
    using Type = rog_map::CellType;
    using Reason = rog_map::ProjectionClassReason;
    struct Case {
        rog_map::ColumnStats stats;
        Type type;
        Reason reason;
    };
    const Case cases[] = {
        {column(0, 0, 1, 1), Type::UNKNOWN, Reason::INSUFFICIENT_OBSERVATION},
        {column(0, 0, 0), Type::FREE, Reason::EMPTY_COLUMN},
        {column(20, 22, 3), Type::PASSABLE, Reason::THIN_SURFACE},
        {column(-3, 17, 21), Type::OCCUPIED, Reason::SOLID_VERTICAL_WALL},
        {column(0, 7, 2), Type::PASSABLE, Reason::HOLLOW_TUNNEL},
        {column(0, 7, 6), Type::OCCUPIED, Reason::AMBIGUOUS_OCCUPIED},
        {column(0, 3, 2), Type::OCCUPIED, Reason::AMBIGUOUS_OCCUPIED},
    };
    for (const auto& value : cases) {
        rog_map::ProjectionLayer layer;
        update(layer, config(), value.stats);
        const auto& cell = layer.cells()[kCenter];
        EXPECT_EQ(cell.raw_type, value.type);
        EXPECT_EQ(cell.type, value.type);
        EXPECT_EQ(cell.raw_reason, value.reason);
    }
}

TEST(ProjectionColumn, HeightAndOccupancyRatioComeFromVoxelColumn) {
    rog_map::ProjectionLayer layer;
    update(layer, config(), column(-2, 5, 2));
    const auto& cell = layer.cells()[kCenter];
    EXPECT_NEAR(cell.height_delta, 0.35, 1e-7);
    EXPECT_NEAR(cell.vertical_occupancy_ratio, 1.0 / 7.0, 1e-7);
    EXPECT_EQ(cell.raw_reason, rog_map::ProjectionClassReason::HOLLOW_TUNNEL);
}

TEST(ProjectionColumn, MalformedOccupiedHeightCannotBecomeFree) {
    auto stats = column(0, 5, 2);
    stats.occupied_z_min_abs = std::numeric_limits<double>::quiet_NaN();
    rog_map::ProjectionLayer layer;
    update(layer, config(), stats);
    EXPECT_EQ(layer.cells()[kCenter].type, rog_map::CellType::OCCUPIED);
    EXPECT_EQ(layer.mask()[kCenter], 0U);
}

TEST(ProjectionColumn, TunnelUsesOnlyConfiguredSpanAndOccupancyRatio) {
    const auto stats = column(0, 7, 2);
    for (int variant = 0; variant < 3; ++variant) {
        auto cfg = config();
        if (variant == 1)
            cfg.tunnel_height_delta_max = 0.30;
        if (variant == 2)
            cfg.tunnel_occupancy_ratio_max = 0.10;
        rog_map::ProjectionLayer layer;
        update(layer, cfg, stats);
        EXPECT_EQ(layer.cells()[kCenter].type,
            variant == 0 ? rog_map::CellType::PASSABLE : rog_map::CellType::OCCUPIED);
        EXPECT_EQ(layer.terrainLabels()[kCenter], variant == 0 ? 3U : 1U);
    }
}

TEST(ProjectionColumn, NeighboringHeightsDoNotOverrideThinColumnClassification) {
    rog_map::ProjectionLayer layer;
    layer.updateFull(kSize, kSize, kResolution, Eigen::Vector2d::Zero(), 1.0, config(),
        [](int x, int) { return x < 4 ? column(0, 0, 1) : column(6, 6, 1); });
    for (const auto& cell : layer.cells())
        EXPECT_EQ(cell.type, rog_map::CellType::PASSABLE);
    for (const auto mask : layer.mask())
        EXPECT_EQ(mask, 1U);
}

TEST(ProjectionColumn, HorizontalGradeAndWavesDoNotGenerateExtraTerrainLabels) {
    for (bool wave : {false, true}) {
        rog_map::ProjectionLayer layer;
        layer.updateFull(
            kSize, kSize, kResolution, Eigen::Vector2d::Zero(), 1.0, config(), [wave](int x, int) {
                const int z = wave ? static_cast<int>(std::round(std::sin(x * 1.5))) : x;
                return column(z, z, 1);
            });
        const auto geometry = layer.terrainGeometry();
        for (const auto label : geometry.labels)
            EXPECT_EQ(label, 0U);
        for (const auto x : geometry.uphill_x)
            EXPECT_FLOAT_EQ(x, 0.0F);
        for (const auto y : geometry.uphill_y)
            EXPECT_FLOAT_EQ(y, 0.0F);
    }
}

TEST(ProjectionColumn, DirtyUpdateAgreesWithFullUpdateAndClearsOldObstacle) {
    const auto scanner = [](int x, int y) {
        return x == 4 && y == 4 ? column(0, 20, 21) : column(0, 0, 1);
    };
    rog_map::ProjectionLayer full, dirty;
    auto cfg = config();
    full.updateFull(kSize, kSize, kResolution, Eigen::Vector2d::Zero(), 1.0, cfg, scanner);
    update(dirty, cfg, column(0, 0, 1));
    dirty.updateDirty(
        kSize, kSize, kResolution, Eigen::Vector2d::Zero(), 2.0, cfg, scanner, {kCenter}, false);
    EXPECT_EQ(dirty.values(), full.values());
    EXPECT_EQ(dirty.mask(), full.mask());
    dirty.updateDirty(
        kSize, kSize, kResolution, Eigen::Vector2d::Zero(), 3.0, cfg,
        [](int, int) { return column(0, 0, 1); }, {kCenter}, false);
    EXPECT_EQ(dirty.cells()[kCenter].type, rog_map::CellType::PASSABLE);
    EXPECT_EQ(dirty.mask()[kCenter], 1U);
}

TEST(ProjectionColumn, UnknownPolicyAndPassableCostRemainIndependentOfClassification) {
    for (bool blocked : {false, true}) {
        auto cfg = config();
        cfg.unknown_as_occupied = blocked;
        rog_map::ProjectionLayer layer;
        update(layer, cfg, column(0, 0, 0, 0));
        EXPECT_EQ(layer.cells()[kCenter].raw_type, rog_map::CellType::UNKNOWN);
        EXPECT_EQ(layer.mask()[kCenter], blocked ? 0U : 1U);
        EXPECT_EQ(layer.values()[kCenter], blocked ? 254U : 255U);
    }
    auto cfg = config();
    cfg.passable_as_free = false;
    cfg.passable_cost = 60;
    rog_map::ProjectionLayer layer;
    update(layer, cfg, column(0, 0, 1));
    EXPECT_EQ(layer.values()[kCenter], 60U);
    EXPECT_EQ(layer.mask()[kCenter], 1U);
}

TEST(ProjectionColumn, MaskFilterFillsSurroundedCellAndDirtyUpdateClearsIt) {
    auto cfg = config();
    cfg.mask_filter_en = true;
    cfg.fill_occ_min = 8;
    rog_map::ProjectionLayer layer;
    layer.updateFull(
        kSize, kSize, kResolution, Eigen::Vector2d::Zero(), 1.0, cfg, [](int x, int y) {
            if (x == 4 && y == 4)
                return column(0, 0, 0);
            const bool ring = std::abs(x - 4) <= 1 && std::abs(y - 4) <= 1 && (x != 4 || y != 4);
            return ring ? column(0, 20, 21) : column(0, 0, 1);
        });
    EXPECT_EQ(layer.cells()[kCenter].raw_type, rog_map::CellType::FREE);
    EXPECT_EQ(layer.cells()[kCenter].type, rog_map::CellType::OCCUPIED);
    EXPECT_EQ(layer.mask()[kCenter], 0U);
    std::vector<int> dirty;
    for (int y = 3; y <= 5; ++y)
        for (int x = 3; x <= 5; ++x)
            if (x != 4 || y != 4)
                dirty.push_back(y * kSize + x);
    layer.updateDirty(
        kSize, kSize, kResolution, Eigen::Vector2d::Zero(), 2.0, cfg,
        [](int, int) { return column(0, 0, 1); }, dirty, false);
    EXPECT_EQ(layer.cells()[kCenter].type, rog_map::CellType::FREE);
    EXPECT_EQ(layer.mask()[kCenter], 1U);
}

TEST(ProjectionColumn, ObstacleHoldAndHysteresisStillDelayClearing) {
    rog_map::ProjectionLayer layer;
    auto cfg = config();
    cfg.obstacle_hold_time = 1.5;
    update(layer, cfg, column(0, 20, 21), 1.0);
    update(layer, cfg, column(0, 0, 1), 2.0);
    EXPECT_EQ(layer.cells()[kCenter].type, rog_map::CellType::OCCUPIED);
    EXPECT_FALSE(layer.advanceObstacleClearance(3.0, cfg));
    EXPECT_TRUE(layer.advanceObstacleClearance(3.6, cfg));
    EXPECT_EQ(layer.cells()[kCenter].type, rog_map::CellType::PASSABLE);

    cfg.obstacle_hold_time = 0.0;
    cfg.hysteresis_en = true;
    cfg.hysteresis_count = 2;
    update(layer, cfg, column(0, 20, 21), 4.0);
    update(layer, cfg, column(0, 0, 1), 5.0);
    EXPECT_EQ(layer.cells()[kCenter].type, rog_map::CellType::OCCUPIED);
    update(layer, cfg, column(0, 0, 1), 6.0);
    EXPECT_EQ(layer.cells()[kCenter].type, rog_map::CellType::PASSABLE);
}

TEST(BodyReturnFilter, UsesRotatedSquareAndPreservesNearbyWallReturns) {
    super_utils::Pose pose{super_utils::Vec3f(1.0, 2.0, 0.0),
        super_utils::Quatf(Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ()))};
    const double half_side = 0.302 / std::sqrt(2.0);
    const Eigen::Vector2d axis(std::sqrt(0.5), std::sqrt(0.5));
    const Eigen::Vector2d center(1.0, 2.0);
    const rog_map::BodyReturnFilter filter(pose, 0.302);
    const Eigen::Vector2d self = center + axis * (half_side - 0.01);
    const Eigen::Vector2d wall = center + axis * (half_side + 0.01);
    EXPECT_TRUE(filter.contains(self.x(), self.y()));
    EXPECT_FALSE(filter.contains(wall.x(), wall.y()));
    EXPECT_FALSE(rog_map::BodyReturnFilter(pose, 0.0).contains(self.x(), self.y()));
}
} // namespace
