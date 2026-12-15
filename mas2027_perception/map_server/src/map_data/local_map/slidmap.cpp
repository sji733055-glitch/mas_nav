// Adapted from ROG-Map.
// Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong.
// SPDX-License-Identifier: LGPL-3.0-or-later
#include "map_data/local_map/slidmap.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace map_data {

void SlidingMap::initSlidingMap(const Vec3i& half_map_size_i, const double& resolution,
    const double& sliding_thresh, const Vec3f& fix_map_origin) {
    if (had_been_initialized) {
        throw std::runtime_error(" -- [SlidingMap]: init can only be called once!");
    }
    // 排除无效分辨率、非有限坐标和负尺寸，避免除零及后续索引运算失效。
    if (!std::isfinite(resolution) || resolution <= 0.0 || !std::isfinite(1.0 / resolution) ||
        !std::isfinite(sliding_thresh) || !fix_map_origin.allFinite() ||
        (half_map_size_i.array() < 0).any()) {
        throw std::invalid_argument("invalid sliding map configuration");
    }

    SlidMap_Config.resolution = resolution;
    SlidMap_Config.resolution_inv = 1.0 / resolution;
    SlidMap_Config.sliding_thresh = sliding_thresh;
    SlidMap_Config.fix_map_origin = fix_map_origin;
    SlidMap_Config.half_map_size_i = half_map_size_i;
    // Config 已完成米到格数的转换；这里只建立奇数格数和固定存储大小。
    std::int64_t cell_count = 1;
    for (int axis = 0; axis < 3; ++axis) {
        const auto extent = 2 * std::int64_t(SlidMap_Config.half_map_size_i[axis]) + 1;
        if (extent > std::numeric_limits<int>::max() ||
            cell_count > std::numeric_limits<int>::max() / extent) {
            throw std::overflow_error("sliding map cell count exceeds int range");
        }
        SlidMap_Config.map_size_i[axis] = static_cast<int>(extent);
        cell_count *= extent;
    }
    SlidMap_Config.map_vox_num = static_cast<int>(cell_count);
    const Vec3f map_size_d = SlidMap_Config.map_size_i.cast<double>() * resolution;
    if (!map_size_d.allFinite()) {
        throw std::overflow_error("aligned sliding map size exceeds coordinate range");
    }

    // 提前建立有效的原点与边界，避免首次滑动读取未初始化状态。
    // 原点对齐到其所在栅格的角点；这里只更新几何，不调用派生类的虚清理函数，
    // 因为基类构造期间派生类的体素存储尚未建立。
    Vec3i origin_index;
    posToGlobalIndex(fix_map_origin, origin_index);
    const Vec3f origin_position = origin_index.cast<double>() * SlidMap_Config.resolution;
    updateLocalMapOriginAndBound(origin_position, origin_index);
    had_been_initialized = true;
}

void SlidingMap::printMapInformation() {
    std::cout << "\tresolution: " << SlidMap_Config.resolution << std::endl;
    std::cout << "\tlocal_map_size_cells: " << SlidMap_Config.map_size_i.transpose()
              << std::endl;
    std::cout << "\tlocal_map_size_meters: "
              << SlidMap_Config.map_size_i.cast<double>().transpose() * SlidMap_Config.resolution << std::endl;
}

bool SlidingMap::insideLocalMap(const Vec3f& pos) const {
    // 先求位置所属栅格，再检查索引，保持与 floor 坐标约定一致。
    Vec3i id_g;
    posToGlobalIndex(pos, id_g);
    return insideLocalMap(id_g);
}

bool SlidingMap::insideLocalMap(const Vec3i& id_g) const {
    // 直接比较全局索引闭区间，避免做索引相减时发生整数溢出。
    return (id_g.array() >= local_map_bound_min_i_.array()).all() &&
           (id_g.array() <= local_map_bound_max_i_.array()).all();
}

void SlidingMap::validateOriginIndex(const Vec3i& origin) const {
    // 即使原点本身合法，窗口两端也可能越界，因此用 64 位整数检查完整窗口。
    for (int axis = 0; axis < 3; ++axis) {
        const auto lower = std::int64_t(origin[axis]) - SlidMap_Config.half_map_size_i[axis];
        const auto upper = std::int64_t(origin[axis]) + SlidMap_Config.half_map_size_i[axis];
        if (lower < std::numeric_limits<int>::min() || upper > std::numeric_limits<int>::max()) {
            throw std::out_of_range("sliding window exceeds grid index range");
        }
    }
}

void SlidingMap::updateLocalMapOriginAndBound(
    const Vec3f& new_origin_position, const Vec3i& new_origin_index) {
    validateOriginIndex(new_origin_index);
    // 同步原点的两种表示；窗口边界由全局原点索引和半窗口格数确定。
    local_map_origin_i_ = new_origin_index;
    local_map_origin_d_ = new_origin_position;

    local_map_bound_max_i_ = local_map_origin_i_ + SlidMap_Config.half_map_size_i;
    local_map_bound_min_i_ = local_map_origin_i_ - SlidMap_Config.half_map_size_i;

    // 米制边界取首尾栅格中心，不能直接当作窗口外轮廓的角点坐标。
    globalIndexToPos(local_map_bound_min_i_, local_map_bound_min_d_);
    globalIndexToPos(local_map_bound_max_i_, local_map_bound_max_d_);
}

void SlidingMap::clearMemoryOutOfMap(const std::vector<int>& clear_id, const int& i) {
    // 固定待清理轴，遍历另外两轴的全部槽位，逐个清理与该轴垂直的切片。
    std::vector<int> ids{i, (i + 1) % 3, (i + 2) % 3};
    for (const auto& idd : clear_id) {
        for (int x = -SlidMap_Config.half_map_size_i(ids[1]);
             x <= SlidMap_Config.half_map_size_i(ids[1]); x++) {
            for (int y = -SlidMap_Config.half_map_size_i(ids[2]);
                 y <= SlidMap_Config.half_map_size_i(ids[2]); y++) {
                Vec3i temp_clear_id;
                temp_clear_id(ids[0]) = idd;
                temp_clear_id(ids[1]) = x;
                temp_clear_id(ids[2]) = y;
                // 具体体素、概率或计数的清理由派生类负责。
                resetCell(getLocalIndexHash(temp_clear_id));
            }
        }
    }
}

void SlidingMap::mapSliding(const Vec3f& odom) {
    // 1. 将目标位置对齐到栅格角点；窗口只按整数格移动。
    Vec3i new_origin_index;
    posToGlobalIndex(odom, new_origin_index);
    Vec3f new_origin_position = new_origin_index.cast<double>() * SlidMap_Config.resolution;
    // 2. 清理数据前先检查新窗口是否合法；用 64 位差值避免大跨度移动时溢出。
    validateOriginIndex(new_origin_index);
    const auto shift_cells =
        (new_origin_index.cast<std::int64_t>() - local_map_origin_i_.cast<std::int64_t>())
            .eval();
    for (long unsigned int i = 0; i < 3; i++) {
        if (shift_cells[i] >= SlidMap_Config.map_size_i[i] ||
            shift_cells[i] <= -std::int64_t(SlidMap_Config.map_size_i[i])) {
            // 任一轴移动达到窗口完整格数，新旧窗口就不再重叠，直接清空整图。
            resetLocalMap();
            updateLocalMapOriginAndBound(new_origin_position, new_origin_index);
            return;
        }
    }
    // 未走整图清理时，位移绝对值小于窗口格数，可以安全转回 int。
    const Vec3i shift_num = shift_cells.cast<int>();
    // 将坐标循环映射到闭区间 [a, b]；补偿 C++ 负数取余可能得到负值的情况。
    static auto normalize = [](std::int64_t x, int a, int b) -> int {
        const std::int64_t range = std::int64_t(b) - a + 1;
        const auto y = (x - a) % range;
        return static_cast<int>((y < 0 ? y + range : y) + a);
    };

    // 3. 各轴分别清理移出窗口的旧切片，其槽位随后由另一侧移入的新栅格复用。
    // 重叠区域不搬移数据；多轴同时移动时，交界处槽位可能被重复清理。
    for (int i = 0; i < 3; i++) {
        if (shift_num[i] == 0) {
            continue;
        }
        // 以旧窗口的最小全局索引为起点，定位需要清理的环形槽位。
        int min_id_g = -SlidMap_Config.half_map_size_i(i) + local_map_origin_i_(i);
        int min_id_l = min_id_g % SlidMap_Config.map_size_i(i);
        std::vector<int> clear_id;
        if (shift_num(i) > 0) {
            // 正向移动：旧窗口最小索引一侧的切片移出。
            for (int k = 0; k < shift_num(i); k++) {
                const int temp_id =
                    normalize(std::int64_t(min_id_l) + k, -SlidMap_Config.half_map_size_i(i),
                        SlidMap_Config.half_map_size_i(i));
                clear_id.push_back(temp_id);
            }
        } else {
            // 负向移动：从最小索引的前一环形槽位反向遍历，即旧窗口最大索引一侧。
            for (int k = -1; k >= shift_num(i); k--) {
                const int temp_id =
                    normalize(std::int64_t(min_id_l) + k, -SlidMap_Config.half_map_size_i(i),
                        SlidMap_Config.half_map_size_i(i));
                clear_id.push_back(temp_id);
            }
        }

        if (clear_id.empty()) {
            continue;
        }
        clearMemoryOutOfMap(clear_id, i);
    }

    // 4. 旧槽位清理完成后再提交新原点与边界。
    updateLocalMapOriginAndBound(new_origin_position, new_origin_index);
}

int SlidingMap::getLocalIndexHash(const Vec3i& id_in) const {
    // 先将 [-half, half] 平移到 [0, size - 1]，再按 x、y、z 展开；z 轴连续存储。
    Vec3i id = id_in + SlidMap_Config.half_map_size_i;
    return id(0) * SlidMap_Config.map_size_i(1) * SlidMap_Config.map_size_i(2) +
           id(1) * SlidMap_Config.map_size_i(2) + id(2);
}

void SlidingMap::posToGlobalIndex(const Vec3f& pos, Vec3i& id) const {
    for (int axis = 0; axis < 3; ++axis) {
        posToGlobalIndex(pos[axis], id[axis]);
    }
}

void SlidingMap::posToGlobalIndex(const double& pos, int& id) const {
    // 向下取整而非向零截断，例如分辨率为 1 米时，-0.2 米属于索引 -1。
    const double value = std::floor(pos * SlidMap_Config.resolution_inv);
    // 转为整数前检查 NaN、无穷及越界，避免无效的浮点到整数转换。
    if (!std::isfinite(value) || value < std::numeric_limits<int>::min() ||
        value > std::numeric_limits<int>::max()) {
        throw std::out_of_range("position exceeds grid index range");
    }
    id = static_cast<int>(value);
}

void SlidingMap::globalIndexToPos(const Vec3i& id_g, Vec3f& pos) const {
    // 全局索引标识栅格角点，加半格得到栅格中心坐标。
    pos = (id_g.cast<double>() + Vec3f(0.5, 0.5, 0.5)) * SlidMap_Config.resolution;
}

void SlidingMap::globalIndexToLocalIndex(const Vec3i& id_g, Vec3i& id_l) const {
    for (int i = 0; i < 3; ++i) {
        // ROG-Map 论文式 (7)：按窗口格数取余，使相隔一个窗口的索引共享同一槽位。
        id_l(i) = id_g(i) % SlidMap_Config.map_size_i(i);
        // 论文式 (8)：统一正负余数到 [-half, half]，得到环形局部索引。
        if (id_l(i) > SlidMap_Config.half_map_size_i(i)) {
            id_l(i) -= SlidMap_Config.map_size_i(i);
        } else if (id_l(i) < -SlidMap_Config.half_map_size_i(i)) {
            id_l(i) += SlidMap_Config.map_size_i(i);
        }
        //        id_l(i) += id_l(i) > SlidMap_Config.half_map_size_i(i) ? -SlidMap_Config.map_size_i(i) : 0;
        //        id_l(i) += id_l(i) < -SlidMap_Config.half_map_size_i(i) ? SlidMap_Config.map_size_i(i) : 0;
    }
}

void SlidingMap::localIndexToGlobalIndex(const Vec3i& id_l, Vec3i& id_g) const {
    for (int i = 0; i < 3; ++i) {
        // 找到当前窗口最小全局索引及其环形局部索引，作为反向映射的起点。
        int min_id_g = -SlidMap_Config.half_map_size_i(i) + local_map_origin_i_(i);
        int min_id_l = min_id_g % SlidMap_Config.map_size_i(i);
        min_id_l -= min_id_l > SlidMap_Config.half_map_size_i(i)
                        ? SlidMap_Config.map_size_i(i)
                        : 0;
        min_id_l += min_id_l < -SlidMap_Config.half_map_size_i(i)
                        ? SlidMap_Config.map_size_i(i)
                        : 0;
        // 相对起点的负偏移需加一圈，恢复为窗口内 [0, size - 1] 的偏移。
        int cur_dis_to_min_id = id_l(i) - min_id_l;
        cur_dis_to_min_id = (cur_dis_to_min_id) < 0
                                ? (SlidMap_Config.map_size_i(i) + cur_dis_to_min_id)
                                : cur_dis_to_min_id;
        int cur_id = cur_dis_to_min_id + min_id_g;
        id_g(i) = cur_id;
    }
}

void SlidingMap::localIndexToPos(const Vec3i& id_l, Vec3f& pos) const {
    // 与 localIndexToGlobalIndex 使用相同的环形逆映射，最后直接输出栅格中心。
    for (int i = 0; i < 3; ++i) {
        int min_id_g = -SlidMap_Config.half_map_size_i(i) + local_map_origin_i_(i);

        int min_id_l = min_id_g % SlidMap_Config.map_size_i(i);
        min_id_l -= min_id_l > SlidMap_Config.half_map_size_i(i)
                        ? SlidMap_Config.map_size_i(i)
                        : 0;
        min_id_l += min_id_l < -SlidMap_Config.half_map_size_i(i)
                        ? SlidMap_Config.map_size_i(i)
                        : 0;

        int cur_dis_to_min_id = id_l(i) - min_id_l;
        cur_dis_to_min_id = (cur_dis_to_min_id) < 0
                                ? (SlidMap_Config.map_size_i(i) + cur_dis_to_min_id)
                                : cur_dis_to_min_id;
        int cur_id = cur_dis_to_min_id + min_id_g;
        pos(i) = (cur_id + 0.5) * SlidMap_Config.resolution;
    }
}

void SlidingMap::hashIdToLocalIndex(const int& hash_id, Vec3i& id) const {
    // 按 yz 平面大小和 z 轴长度依次解出三个非负坐标，再平移回 [-half, half]。
    id(0) = hash_id / (SlidMap_Config.map_size_i(1) * SlidMap_Config.map_size_i(2));
    id(1) =
        (hash_id - id(0) * SlidMap_Config.map_size_i(1) * SlidMap_Config.map_size_i(2)) /
        SlidMap_Config.map_size_i(2);
    id(2) = hash_id -
            id(0) * SlidMap_Config.map_size_i(1) * SlidMap_Config.map_size_i(2) -
            id(1) * SlidMap_Config.map_size_i(2);
    id -= SlidMap_Config.half_map_size_i;
}

void SlidingMap::hashIdToGlobalIndex(const int& hash_id, Vec3i& id_g) const {
    // 先解码存储槽位，再根据当前窗口恢复该槽位此时对应的全局索引。
    Vec3i id;
    id(0) = hash_id / (SlidMap_Config.map_size_i(1) * SlidMap_Config.map_size_i(2));
    id(1) =
        (hash_id - id(0) * SlidMap_Config.map_size_i(1) * SlidMap_Config.map_size_i(2)) /
        SlidMap_Config.map_size_i(2);
    id(2) = hash_id -
            id(0) * SlidMap_Config.map_size_i(1) * SlidMap_Config.map_size_i(2) -
            id(1) * SlidMap_Config.map_size_i(2);
    id -= SlidMap_Config.half_map_size_i;
    localIndexToGlobalIndex(id, id_g);
}

void SlidingMap::hashIdToPos(const int& hash_id, Vec3f& pos) const {
    // 一维存储下标 -> 环形局部索引 -> 当前窗口内栅格中心。
    Vec3i id;
    hashIdToLocalIndex(hash_id, id);
    localIndexToPos(id, pos);
}

int SlidingMap::getHashIndexFromPos(const Vec3f& pos) const {
    // 米制位置 -> 全局索引 -> 环形局部索引 -> 一维存储下标；此处不检查窗口范围。
    Vec3i id_g, id_l;
    posToGlobalIndex(pos, id_g);
    globalIndexToLocalIndex(id_g, id_l);
    return getLocalIndexHash(id_l);
}

int SlidingMap::getHashIndexFromGlobalIndex(const Vec3i& id_g) const {
    // 直接从全局索引计算存储下标；调用方须先保证该格子属于当前窗口。
    Vec3i id_l;
    globalIndexToLocalIndex(id_g, id_l);
    return getLocalIndexHash(id_l);
}

} // namespace map_data
