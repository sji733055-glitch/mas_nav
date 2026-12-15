#pragma once
#include <vector>
#include "mas2027_nav_executor/environment/map_query.hpp"
#include "map_server/msg/grid_map.hpp"

namespace nav_grid {
using GridMap = map_server::msg::GridMap;

class GridMapQuery final : public MapQueryInterface {
public:
    explicit GridMapQuery(GridMap::ConstSharedPtr grid);
    const GridMap& grid() const {
        return *grid_;
    }
    bool worldToMap(double x, double y, unsigned& mx, unsigned& my) const override;
    void mapToWorld(unsigned mx, unsigned my, double& x, double& y) const override;
    unsigned sizeX() const override {
        return grid_->width;
    }
    unsigned sizeY() const override {
        return grid_->height;
    }
    double resolution() const override {
        return grid_->resolution;
    }
    double originX() const override {
        return grid_->origin_x;
    }
    double originY() const override {
        return grid_->origin_y;
    }
    double snapshotStampSeconds() const override;
    bool isValid(unsigned mx, unsigned my) const override {
        return mx < sizeX() && my < sizeY();
    }
    bool isFree(unsigned mx, unsigned my) const override {
        return value(mx, my) == 0;
    }
    uint8_t value(unsigned mx, unsigned my) const override {
        return isValid(mx, my) ? costs_[my * sizeX() + mx] : 255;
    }
    const unsigned char* values() const override {
        return costs_.data();
    }
    QueryResult query(const Eigen::Vector3d& position) const override;

private:
    GridMap::ConstSharedPtr grid_;
    std::vector<uint8_t> costs_;
};
using GridPtr = std::shared_ptr<const GridMapQuery>;
} // namespace nav_grid
