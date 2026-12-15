#include "mas2027_nav_executor/path_planner/search/astar.hpp"

#include <limits>

namespace minco_planner {

bool Astar::createPath(const nav_grid::MapQueryInterface& map, mas2027_nav_executor::GridCell start,
    mas2027_nav_executor::GridCell goal, bool allow_unknown, mas2027_nav_executor::GridPath& path,
    const std::function<bool()>& cancelled) {
    path.clear();
    const auto* costs = map.values();
    if (!costs || !map.isValid(start.x, start.y) || !map.isValid(goal.x, goal.y))
        return false;
    const unsigned width = map.sizeX(), height = map.sizeY();
    const unsigned count = width * height;
    auto free = [&](unsigned x, unsigned y) {
        const auto cost = costs[y * width + x];
        return cost < 253 || (cost == 255 && allow_unknown);
    };
    if (!free(start.x, start.y) || !free(goal.x, goal.y))
        return false;
    const unsigned first = start.y * width + start.x, last = goal.y * width + goal.x;
    potential_.assign(count, std::numeric_limits<float>::infinity());
    parent_.assign(count, count);
    pending_.assign(count, false);
    potential_[last] = 0.0f;
    current_.assign(1, last);

    // 从终点反向传播，记录实际到达的父格。分别检查行列，禁止跨行和穿过对角障碍。
    constexpr int offsets[][2] = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    while (!current_.empty()) {
        next_.clear();
        for (const auto cell : current_) {
            if (cancelled && cancelled())
                return false;
            pending_[cell] = false;
            if (cell == first) {
                for (unsigned i = first; i != last; i = parent_[i]) {
                    if (i >= count || path.size() >= count)
                        return false;
                    path.push_back({i % width, i / width});
                }
                if (path.empty())
                    path.push_back(start);
                path.push_back(goal);
                return true;
            }
            const unsigned x = cell % width, y = cell / width;
            for (const auto& [dx, dy] : offsets) {
                const unsigned nx = x + dx, ny = y + dy;
                if (nx >= width || ny >= height || !free(nx, ny))
                    continue;
                const bool diagonal = dx && dy;
                if (diagonal && (!free(nx, y) || !free(x, ny)))
                    continue;
                const unsigned neighbor = ny * width + nx;
                const float step = diagonal ? 1.41421356f : 1.0f;
                const float candidate = potential_[cell] + (10.0f + 3.0f * costs[neighbor]) * step;
                if (candidate >= potential_[neighbor])
                    continue;
                potential_[neighbor] = candidate;
                parent_[neighbor] = cell;
                if (!pending_[neighbor]) {
                    next_.push_back(neighbor);
                    pending_[neighbor] = true;
                }
            }
        }
        current_.swap(next_);
    }
    return false;
}

} // namespace minco_planner
