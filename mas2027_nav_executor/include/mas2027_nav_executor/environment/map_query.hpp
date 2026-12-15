#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <limits>
#include <memory>

namespace nav_grid {
enum class QueryStatus { OK, OUT_OF_MAP, NONFINITE_INPUT, INVALID_FIELD };

inline const char* queryStatusName(QueryStatus status) {
    switch (status) {
    case QueryStatus::OK:
        return "ok";
    case QueryStatus::OUT_OF_MAP:
        return "out_of_map";
    case QueryStatus::NONFINITE_INPUT:
        return "nonfinite_input";
    default:
        return "invalid_field";
    }
}

struct QueryResult {
    bool ok{false};
    QueryStatus status{QueryStatus::INVALID_FIELD};
    double distance{std::numeric_limits<double>::quiet_NaN()};
    Eigen::Vector3d gradient{Eigen::Vector3d::Zero()};
    uint64_t revision{0};
};

// Search consumes byte costs. Optimizers sample the same immutable grid in metres.
class MapQueryInterface {
public:
    virtual ~MapQueryInterface() = default;
    virtual bool worldToMap(double x, double y, unsigned& mx, unsigned& my) const = 0;
    virtual void mapToWorld(unsigned mx, unsigned my, double& x, double& y) const = 0;
    virtual unsigned sizeX() const = 0;
    virtual unsigned sizeY() const = 0;
    virtual double resolution() const = 0;
    virtual double originX() const = 0;
    virtual double originY() const = 0;
    virtual double snapshotStampSeconds() const {
        return std::numeric_limits<double>::quiet_NaN();
    }
    virtual uint8_t value(unsigned mx, unsigned my) const = 0;
    virtual const unsigned char* values() const = 0;
    virtual bool isValid(unsigned mx, unsigned my) const = 0;
    virtual bool isFree(unsigned mx, unsigned my) const = 0;
    virtual QueryResult query(const Eigen::Vector3d& position) const = 0;
    virtual bool evaluate(
        const Eigen::Vector3d& position, double& distance, Eigen::Vector3d& gradient) const {
        const auto sample = query(position);
        distance = sample.distance;
        gradient = sample.gradient;
        return sample.ok;
    }
};
using QueryPtr = std::shared_ptr<const MapQueryInterface>;
} // namespace nav_grid
