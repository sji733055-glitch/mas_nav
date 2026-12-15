#include <rog_map/projection_layer.hpp>

namespace rog_map {

TerrainGeometry ProjectionLayer::terrainGeometry() const {
    TerrainGeometry geometry;
    geometry.labels.assign(cells_.size(), 255U);
    geometry.uphill_x.assign(cells_.size(), 0.0f);
    geometry.uphill_y.assign(cells_.size(), 0.0f);
    for (size_t i = 0; i < cells_.size(); ++i) {
        const auto& cell = cells_[i];
        if (cell.type == CellType::OCCUPIED) {
            geometry.labels[i] = 1U;
        } else if (cell.type == CellType::FREE || cell.type == CellType::PASSABLE) {
            geometry.labels[i] = cell.raw_reason == ProjectionClassReason::HOLLOW_TUNNEL ? 3U : 0U;
        }
    }
    return geometry;
}

std::vector<uint8_t> ProjectionLayer::terrainLabels() const {
    return terrainGeometry().labels;
}

} // namespace rog_map
