#include "map_data/local_map/probmap.hpp"
#include "color_text.hpp"

#include <algorithm>
#include <cstddef>
#include <cmath>
#include <iostream>
#include <limits>
#ifdef _OPENMP
#include <omp.h>
#endif

namespace map_data {
using map_server::color::RESET;
using map_server::color::YELLOW;

namespace {

Vec3f lineBoxIntersectPoint(
    const Vec3f& point, const Vec3f& origin, const Vec3f& box_min, const Vec3f& box_max) {
    const Vec3f direction = point - origin;
    double intersection_t = std::numeric_limits<double>::infinity();
    for (int axis = 0; axis < 3; ++axis) {
        if (std::abs(direction[axis]) <= std::numeric_limits<double>::epsilon()) {
            continue;
        }
        for (const double bound : {box_min[axis], box_max[axis]}) {
            const double t = (bound - origin[axis]) / direction[axis];
            if (t > 0.0 && t < intersection_t) {
                intersection_t = t;
            }
        }
    }
    if (!std::isfinite(intersection_t)) {
        return point;
    }
    return origin + std::max(0.0, intersection_t - 1e-3) * direction;
}

} // namespace

void ProbMap::initProbMap() {
    if (!occupancy_buffer_.empty()) {
        throw std::runtime_error("ProbMap can only be initialized once per instance.");
    }

    initSlidingMap(
        cfg_.half_map_size_i, cfg_.resolution, cfg_.map_sliding_thresh, cfg_.fix_map_origin);

    posToGlobalIndex(cfg_.virtual_ceil_height, SlidMap_Config.virtual_ceil_height_id_g);
    posToGlobalIndex(cfg_.virtual_ground_height, SlidMap_Config.virtual_ground_height_id_g);

    cfg_.virtual_ceil_height = SlidMap_Config.virtual_ceil_height_id_g * cfg_.resolution;
    cfg_.virtual_ground_height = SlidMap_Config.virtual_ground_height_id_g * cfg_.resolution;

    occupancy_buffer_.resize(static_cast<std::size_t>(SlidMap_Config.map_vox_num), 0.0F);
    int map_size = SlidMap_Config.map_size_i.prod();

    //配置raycaster
    raycast_data_.raycaster.setResolution(cfg_.resolution);
    raycast_data_.hit_cnt.resize(static_cast<std::size_t>(map_size), 0);
    raycast_data_.miss_cnt.resize(static_cast<std::size_t>(map_size), 0);
    const auto column_count = static_cast<std::size_t>(SlidMap_Config.map_size_i.x()) *
                              static_cast<std::size_t>(SlidMap_Config.map_size_i.y());
    dirty_column_flags_.resize(column_count, 0U);
    dirty_column_ids_.clear();
    full_layer_refresh_required_ = true;

    resetLocalMap();
}

bool ProbMap::updateProbMap(
    const PointCloud& cloud, const Vec3f& sensor_pos, const Vec3f& map_center_pos) {
    if (!sensor_pos.allFinite() || !map_center_pos.allFinite()) {
        return false;
    }
    if (sensor_pos.z() > cfg_.virtual_ceil_height) {
        std::cout << YELLOW
                  << " -- [LocalMap] Odom above virtual ceil, please check map parameter -- ."
                  << RESET << std::endl;
        return false;
    } else if (sensor_pos.z() < cfg_.virtual_ground_height) {
        std::cout << YELLOW
                  << " -- [LocalMap] Odom below virtual ground, please check map parameter -- ."
                  << RESET << std::endl;
        return false;
    }

    Vec3i map_center_i;
    posToGlobalIndex(map_center_pos, map_center_i);
    // 中心越界时先移动窗口并全量标脏，本帧不处理点云。
    if (!insideLocalMap(map_center_i)) {
        mapSliding(map_center_pos);
        markAllDirtyColumns();
        return false;
    }

    // 局部模块始终启用滑窗；负阈值等同于 0，不再用于关闭滑动。
    const double sliding_thresh = std::max(0.0, cfg_.map_sliding_thresh);
    const bool center_cell_changed = (map_center_i.array() != local_map_origin_i_.array()).any();
    if (map_empty_ ||
        (center_cell_changed && (map_center_pos - local_map_origin_d_).norm() > sliding_thresh)) {
        mapSliding(map_center_pos);
        markAllDirtyColumns();
    }
    // 地图中心可以与传感器位置不同，但射线起点必须在当前窗口内。
    if (!insideLocalMap(sensor_pos)) {
        return false;
    }
    updateLocalBox(sensor_pos);
    raycastProcessParallel(cloud, sensor_pos);
    const bool has_updates = !raycast_data_.update_cache_id_g.empty();
    probabilisticMapFromCache();
    if (has_updates) {
        map_empty_ = false;
    }
    return has_updates;
}

void ProbMap::updateLocalBox(const Vec3f& cur_odom) {
    std::lock_guard<std::mutex> lck(raycast_data_.raycast_range_mtx);

    Vec3i cur_odom_i;
    posToGlobalIndex(cur_odom, cur_odom_i);
    Vec3i local_updatebox_min_i, local_updatebox_max_i;

    local_updatebox_max_i = cur_odom_i + cfg_.half_local_update_box_i;
    local_updatebox_min_i = cur_odom_i - cfg_.half_local_update_box_i;

    local_updatebox_max_i = local_updatebox_max_i.cwiseMin(local_map_bound_max_i_);
    local_updatebox_min_i = local_updatebox_min_i.cwiseMax(local_map_bound_min_i_);

    globalIndexToPos(local_updatebox_min_i, raycast_data_.local_update_box_min);
    globalIndexToPos(local_updatebox_max_i, raycast_data_.local_update_box_max);

    const Vec3f half_cell = Vec3f::Constant(0.5 * cfg_.resolution);
    //实际更新边界要加上半个体素格子的半径
    raycast_data_.local_update_box_min -= half_cell;
    raycast_data_.local_update_box_max += half_cell;
}

void ProbMap::raycastProcessParallel(const PointCloud& input_cloud, const Vec3f& cur_odom) {
    raycast_data_.cache_box_min = cur_odom;
    raycast_data_.cache_box_max = cur_odom;
    Vec3f raycast_box_min, raycast_box_max;

    {
        std::lock_guard<std::mutex> lck{raycast_data_.raycast_range_mtx};
        raycast_box_max = raycast_data_.local_update_box_max;
        raycast_box_min = raycast_data_.local_update_box_min;
    }

    vec_E<Vec3f> raycasting_cloud;
    vec_E<Vec3i> hit_ids;
    raycasting_cloud.reserve(input_cloud.size());
    hit_ids.reserve(input_cloud.size());

    int temperol_cnt{0};
    //遍历点云
    for (const auto& pcl_p : input_cloud) {
        if (cfg_.intensity_thresh > 0 && pcl_p.intensity < cfg_.intensity_thresh) {
            continue;
        }
        if (temperol_cnt++ % cfg_.point_filt_num) {
            continue;
        }

        Vec3f p(pcl_p.x, pcl_p.y, pcl_p.z);
        Vec3i pt_id_g;
        if (!p.allFinite()) {
            continue;
        }
        const double original_sqr_dis = (p - cur_odom).squaredNorm();
        if (original_sqr_dis <= 0.0 || original_sqr_dis < cfg_.sqr_raycast_range_min) {
            continue;
        }

        //虚拟天花板与地板截断
        bool update_hit{true};
        if (p.z() > cfg_.virtual_ceil_height) {
            update_hit = false;
            const double dz = p.z() - cur_odom.z();
            const double pc = cfg_.virtual_ceil_height - cur_odom.z();
            p = cur_odom + (p - cur_odom) * pc / dz;
        } else if (p.z() < cfg_.virtual_ground_height) {
            update_hit = false;
            const double dz = p.z() - cur_odom.z();
            const double pc = cfg_.virtual_ground_height - cur_odom.z();
            p = cur_odom + (p - cur_odom) * pc / dz;
        }
        //raycast截断
        const double sqr_dis = (p - cur_odom).squaredNorm();
        if (sqr_dis > cfg_.sqr_raycast_range_max) {
            const double k = cfg_.raycast_range_max / sqrt(sqr_dis);
            p = k * (p - cur_odom) + cur_odom;
            update_hit = false;
        }
        if (sqr_dis < cfg_.sqr_raycast_range_min) {
            continue;
        }
        // rayacast box
        if (((p - raycast_box_min).minCoeff() < 0) || ((p - raycast_box_max).maxCoeff() >= 0)) {
            p = lineBoxIntersectPoint(p, cur_odom, raycast_box_min, raycast_box_max);
            update_hit = false;
        }
        const double clipped_sqr_dis = (p - cur_odom).squaredNorm();
        if (clipped_sqr_dis <= 0.0 || clipped_sqr_dis < cfg_.sqr_raycast_range_min) {
            continue;
        }

        raycast_data_.cache_box_min = raycast_data_.cache_box_min.cwiseMin(p);
        raycast_data_.cache_box_max = raycast_data_.cache_box_max.cwiseMax(p);
        raycasting_cloud.push_back(p);

        if (update_hit) {
            posToGlobalIndex(p, pt_id_g);
            // 只有未被截断且确实在窗口内的原始终点才是障碍命中。
            if (insideLocalMap(pt_id_g)) {
                hit_ids.push_back(pt_id_g);
            }
        }
    }

    int num_threads = 1;
#ifdef _OPENMP
    num_threads = std::max(1, cfg_.raycast_num_threads);
#endif
    std::vector<RaycastLocalBuffer> local_buffers(static_cast<size_t>(num_threads));

#ifdef _OPENMP
#pragma omp parallel num_threads(num_threads)
    {
        //并行前的总数据
        const int tid = omp_get_thread_num();
        auto& local = local_buffers[static_cast<size_t>(tid)];

        RayCaster local_raycaster;
        local_raycaster.setResolution(cfg_.resolution);
        Vec3f ray_pt;

#pragma omp for schedule(dynamic, 32)
        //并行计算射线中的无障碍区域
        for (int i = 0; i < static_cast<int>(raycasting_cloud.size()); ++i) {
            const Vec3f& p = raycasting_cloud[static_cast<size_t>(i)];
            const Vec3f raycast_start =
                (p - cur_odom).normalized() * cfg_.raycast_range_min + cur_odom;
            if (!local_raycaster.setInput(raycast_start, p)) {
                continue;
            }
            while (local_raycaster.step(ray_pt)) {
                Vec3i cur_ray_id_g;
                posToGlobalIndex(ray_pt, cur_ray_id_g);
                if (!insideLocalMap(cur_ray_id_g)) {
                    break;
                }
                local.miss_ids.push_back(cur_ray_id_g);
            }
        }
    }

#else
    (void)local_buffers;
#endif
    vec_E<Vec3i> miss_ids;
    size_t miss_count = 0;
    //遍历各线程buffer
    for (const auto& local : local_buffers) {
        miss_count += local.miss_ids.size();
    }
    miss_ids.reserve(miss_count);
    //遍历输入各线程buffer数据
    for (const auto& local : local_buffers) {
        miss_ids.insert(miss_ids.end(), local.miss_ids.begin(), local.miss_ids.end());
    }

    for (const auto& id_g : hit_ids) {
        insertUpdateCandidate(id_g, true);
    }
    for (const auto& id_g : miss_ids) {
        insertUpdateCandidate(id_g, false);
    }
}

void ProbMap::hitPointUpdate(const Vec3f& pos, const int& hash_id, const int& hit_num) {
    float& ret = occupancy_buffer_[static_cast<std::size_t>(hash_id)];
    //获取此格子更新前的类型
    GridType from_type = classifyProb(ret);
    // 更新占据概率
    ret += hit_num * cfg_.l_hit;
    ret = std::max(ret, cfg_.l_min);
    ret = std::min(ret, cfg_.l_max);

    //获取此格子更新后的类型
    const GridType to_type = classifyProb(ret);
    //更新格子状态
    if (to_type != from_type) {
        Vec3i id_g;
        posToGlobalIndex(pos, id_g);
        //该列存在一个格子发生了状态变化，标记该列为脏列
        markDirtyColumn(id_g);
    }
}
void ProbMap::missPointUpdate(const Vec3f& pos, const int& hash_id, const int& hit_num) {
    float& ret = occupancy_buffer_[static_cast<std::size_t>(hash_id)];
    GridType from_type = classifyProb(ret);
    ret += hit_num * cfg_.l_miss;
    ret = std::max(ret, cfg_.l_min);
    ret = std::min(ret, cfg_.l_max);

    const GridType to_type = classifyProb(ret);
    if (to_type != from_type) {
        Vec3i id_g;
        posToGlobalIndex(pos, id_g);
        markDirtyColumn(id_g);
    }
}
GridType ProbMap::classifyProb(const float& prob) const {
    if (isOccupied(prob)) {
        return GridType::OCCUPIED;
    }
    if (isKnownFree(prob)) {
        return GridType::KNOWFREE;
    }
    return GridType::UNKNOW;
}

//标记脏列
void ProbMap::markDirtyColumn(const Vec3i& id_g) {
    if (dirty_column_flags_.empty()) {
        full_layer_refresh_required_ = true;
        return;
    }
    //如果目标格子不在当前滑窗内，则标记全量刷新
    if (!insideLocalMap(id_g)) {
        full_layer_refresh_required_ = true;
        return;
    }
    //全局id转换到局部id（以最小索引为原点）
    const Vec3i min_id = local_map_bound_min_i_;
    const int lx = id_g.x() - min_id.x();
    const int ly = id_g.y() - min_id.y();
    if (lx < 0 || ly < 0 || lx >= SlidMap_Config.map_size_i.x() ||
        ly >= SlidMap_Config.map_size_i.y()) {
        full_layer_refresh_required_ = true;
        return;
    }
    //计算列id
    const int column_id = ly * SlidMap_Config.map_size_i.x() + lx;
    if (column_id < 0 || column_id >= static_cast<int>(dirty_column_flags_.size())) {
        full_layer_refresh_required_ = true;
        return;
    }
    if (!dirty_column_flags_[column_id]) {
        dirty_column_flags_[column_id] = 1U;
        dirty_column_ids_.push_back(column_id);
    }
}

void ProbMap::markAllDirtyColumns() {
    full_layer_refresh_required_ = true;
    dirty_column_ids_.clear();
    std::fill(dirty_column_flags_.begin(), dirty_column_flags_.end(), 0U);
}
//
void ProbMap::probabilisticMapFromCache() {
    //如果缓存非空，则将缓存中的更新应用到概率地图中
    while (!raycast_data_.update_cache_id_g.empty()) {
        Vec3f pos;
        //从缓存中取出一个格子id_g，并将其从缓存中删除
        Vec3i id_g = raycast_data_.update_cache_id_g.front();
        raycast_data_.update_cache_id_g.pop();
        //转换到pos
        Vec3i id_l;
        globalIndexToLocalIndex(id_g, id_l);
        int hash_id = getLocalIndexHash(id_l);
        globalIndexToPos(id_g, pos);
        //根据权重进行概率更新
        const int& hit_count = raycast_data_.hit_cnt[hash_id];
        const int& miss_count = raycast_data_.miss_cnt[hash_id];
        if (raycast_data_.hit_cnt[hash_id] > 0) {
            hitPointUpdate(pos, hash_id, std::min(hit_count, 3));
        } else if (raycast_data_.miss_cnt[hash_id] > 0) {
            missPointUpdate(pos, hash_id, std::min(miss_count, 2));
        }
        // 清空缓存中的计数
        raycast_data_.hit_cnt[hash_id] = 0;
        raycast_data_.miss_cnt[hash_id] = 0;
    }
}

void ProbMap::insertUpdateCandidate(const Vec3i& id_g, bool is_hit) {
    const auto& hash_id = getHashIndexFromGlobalIndex(id_g);
    // 首次操作入队，后续更新只增加计数，避免重复入队

    auto& hit_cnt = raycast_data_.hit_cnt[hash_id];
    auto& miss_cnt = raycast_data_.miss_cnt[hash_id];

    if (hit_cnt == 0 && miss_cnt == 0) {
        raycast_data_.update_cache_id_g.push(id_g);
    }
    if (is_hit) {
        hit_cnt++;
    } else {
        miss_cnt++;
    }
}

void ProbMap::resetLocalMap() {
    std::fill(occupancy_buffer_.begin(), occupancy_buffer_.end(), 0.0F);
    while (!raycast_data_.update_cache_id_g.empty()) {
        raycast_data_.update_cache_id_g.pop();
    }
    std::fill(raycast_data_.hit_cnt.begin(), raycast_data_.hit_cnt.end(), 0);
    std::fill(raycast_data_.miss_cnt.begin(), raycast_data_.miss_cnt.end(), 0);
    raycast_data_.batch_update_counter = 0;
    map_empty_ = true;
    markAllDirtyColumns();
}

void ProbMap::resetCell(const int& hash_id) {
    // SlidingMap 在复用有效槽位时调用，hash_id 已处于存储范围内。
    occupancy_buffer_[static_cast<std::size_t>(hash_id)] = 0.0F;
}

} // namespace map_data
