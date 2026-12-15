#pragma once

#include <functional>
#include <vector>

#include "mas2027_nav_executor/environment/map_query.hpp"
#include "mas2027_nav_executor/path_planner/search/grid_path.hpp"

namespace minco_planner {

// 兼容 use_smac=false 的八邻域波前搜索。缓存只保留索引和代价，不持有地图裸指针。
class Astar {
public:
    bool createPath(const nav_grid::MapQueryInterface& map, mas2027_nav_executor::GridCell start,
        mas2027_nav_executor::GridCell goal, bool allow_unknown,
        mas2027_nav_executor::GridPath& path, const std::function<bool()>& cancelled);

private:
    std::vector<float> potential_;
    std::vector<unsigned> parent_;
    std::vector<bool> pending_;
    std::vector<unsigned> current_, next_;
};

} // namespace minco_planner
