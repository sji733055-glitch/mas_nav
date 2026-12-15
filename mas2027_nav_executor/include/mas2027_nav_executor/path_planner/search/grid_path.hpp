#pragma once

#include <vector>

namespace mas2027_nav_executor {

struct GridCell {
    unsigned x;
    unsigned y;
};

// 两种全局搜索都按起点到终点输出栅格坐标，统一由 GlobalPathSearcher 转到 map。
using GridPath = std::vector<GridCell>;

} // namespace mas2027_nav_executor
