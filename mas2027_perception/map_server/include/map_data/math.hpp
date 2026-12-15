// Adapted from ROG-Map.
// Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong.
// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <vector>

namespace map_data {

// 栅格索引用整数；空间坐标单位为米，沿用 ROGMap 的双精度类型。
// Vec3f 虽然名称带 f，实际存储的是 double。
using Vec3i = Eigen::Vector3i;
using Vec3f = Eigen::Vector3d;
// Eigen 向量容器，沿用 ROGMap 的命名及对齐分配器。
template <typename T> using vec_E = std::vector<T, Eigen::aligned_allocator<T>>;

// 返回数值的符号：正数为 1，零为 0，负数为 -1。
template <typename T> constexpr int signum(T val) {
    return (T(0) < val) - (val < T(0));
}

// 按 x、y、z 的字典序比较三维整数向量。
inline bool vec3iLess(const Vec3i& a, const Vec3i& b) {
    if (a.x() != b.x()) {
        return a.x() < b.x();
    }
    if (a.y() != b.y()) {
        return a.y() < b.y();
    }
    return a.z() < b.z();
}

// 原地排序并移除重复索引，结果保持 x、y、z 的字典序。
inline void uniqueVec3i(vec_E<Vec3i>& ids) {
    std::sort(ids.begin(), ids.end(), vec3iLess);
    ids.erase(std::unique(ids.begin(), ids.end(),
                  [](const Vec3i& a, const Vec3i& b) {
                      return a.x() == b.x() && a.y() == b.y() && a.z() == b.z();
                  }),
        ids.end());
}

} // namespace map_data
