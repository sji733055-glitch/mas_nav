// Adapted from ROG-Map.
// Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong.
// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include "map_data/math.hpp"

#include <vector>

namespace map_data {

// 三维局部地图滑动窗口的抽象基类：维护几何边界与环形存储索引，不持有具体体素数据。
// 窗口始终按传入位置滑动，复用固定数量的存储槽位，保留重叠区域，由派生类清理失效数据。
class SlidingMap {
public:
    // 为旧编译环境提供 Eigen 所需的对齐内存分配，不负责初始化成员数值。
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    SlidingMap() = default;
    virtual ~SlidingMap() = default;

    // 与 ROGMap 一样接收半窗口格数 half_map_size_i；米制尺寸由 Config 提前换算。
    // 完整格数为 2 * half + 1，resolution 单位为米/格；重复初始化会抛异常。
    void initSlidingMap(const Vec3i& half_map_size_i, const double& resolution,
        const double& sliding_thresh, const Vec3f& fix_map_origin);
    // 打印分辨率及窗口尺寸，便于检查配置。
    void printMapInformation();

    // 将窗口移动到 odom 所在栅格；移动阈值由调用方判断，本函数始终执行滑窗更新。
    // 派生类的体素存储必须先就绪，因为滑动可能调用下方的虚函数清理数据。
    void mapSliding(const Vec3f& odom);
    // 判断位置所在栅格或给定全局索引是否落在当前窗口内，索引边界两端均包含。
    bool insideLocalMap(const Vec3f& pos) const;
    bool insideLocalMap(const Vec3i& id_g) const;

protected:
    struct SlidingConfig {
        double resolution{0.0};     // 栅格边长，单位为米。
        double resolution_inv{0.0}; // 分辨率的倒数，用于坐标转索引。
        double sliding_thresh{0.0}; // 供调用方判断的滑动距离阈值，单位为米。
        Vec3f fix_map_origin{Vec3f::Zero()};  // 滑窗初始化时的参考位置。
        Vec3i map_size_i{Vec3i::Zero()};      // 三个轴的完整格数，均为奇数。
        Vec3i half_map_size_i{Vec3i::Zero()}; // 三个轴的半窗口格数。
        int virtual_ceil_height_id_g{0};
        int virtual_ground_height_id_g{0};
        int map_vox_num{0}; // 窗口内体素总数，也是存储槽位总数。

    } SlidMap_Config;

    // 窗口参考原点取中心栅格的角点，不是该栅格中心；_d 为米制坐标，_i 为全局栅格索引。
    Vec3f local_map_origin_d_{Vec3f::Zero()};
    Vec3i local_map_origin_i_{Vec3i::Zero()};
    // 当前窗口的全局索引闭区间：原点索引 ± 半窗口格数。
    Vec3i local_map_bound_min_i_{Vec3i::Zero()};
    Vec3i local_map_bound_max_i_{Vec3i::Zero()};

    // 米制边界表示最外侧栅格的中心，不是整个窗口的外轮廓角点。
    Vec3f local_map_bound_min_d_{Vec3f::Zero()};
    Vec3f local_map_bound_max_d_{Vec3f::Zero()};

    // 纯虚接口：派生类持有实际体素数据，并决定“清空”对应的状态及附属数据处理。
    // 新旧窗口完全不重叠时清空整图；基类构造期间不会调用这两个接口。
    virtual void resetLocalMap() = 0;
    // 清空一维存储下标 hash_id 对应的槽位，供移入的新栅格复用。
    virtual void resetCell(const int& hash_id) = 0;

    // i 为轴编号（0/1/2）；clear_id 为该轴待清理的环形局部坐标，每项对应一个切片。
    void clearMemoryOutOfMap(const std::vector<int>& clear_id, const int& i);
    // 将三维环形局部索引展开成一维存储下标；输入各轴范围为 [-half, half]。
    int getLocalIndexHash(const Vec3i& id_in) const;

    // 使用角点坐标约定：全局索引为 floor(位置 / 分辨率)，负坐标同样向下取整。
    void posToGlobalIndex(const Vec3f& pos, Vec3i& id) const;
    void posToGlobalIndex(const double& pos, int& id) const;
    // 全局索引转栅格中心坐标：(索引 + 0.5) * 分辨率。
    void globalIndexToPos(const Vec3i& id_g, Vec3f& pos) const;
    // 按各轴窗口格数取模并归一化，得到 [-half, half] 内的环形局部索引。
    // 该局部索引标识固定存储槽位，不是相对窗口原点的坐标差。
    void globalIndexToLocalIndex(const Vec3i& id_g, Vec3i& id_l) const;
    // 根据当前窗口恢复槽位对应的全局栅格；窗口滑动后，同一槽位可对应不同栅格。
    void localIndexToGlobalIndex(const Vec3i& id_l, Vec3i& id_g) const;
    // 将环形局部索引转换为当前窗口内对应栅格的中心坐标。
    void localIndexToPos(const Vec3i& id_l, Vec3f& pos) const;

    // 一维存储下标的逆变换；调用方保证 0 <= hash_id < map_vox_num。
    void hashIdToLocalIndex(const int& hash_id, Vec3i& id) const;
    void hashIdToGlobalIndex(const int& hash_id, Vec3i& id_g) const;
    void hashIdToPos(const int& hash_id, Vec3f& pos) const;

    // 仅计算环形存储映射，不检查是否在窗口内；查询外部输入前须先调用 insideLocalMap。
    // 窗口外的格子也可能映射到有效槽位，直接读取会误用窗口内其他格子的数据。
    int getHashIndexFromPos(const Vec3f& pos) const;
    int getHashIndexFromGlobalIndex(const Vec3i& id_g) const;

    // 同步更新原点、索引边界与米制边界，不清理体素存储。
    void updateLocalMapOriginAndBound(
        const Vec3f& new_origin_position, const Vec3i& new_origin_index);

private:
    // 检查原点 ± 半窗口格数是否仍在 int 可表示的索引范围内。
    void validateOriginIndex(const Vec3i& origin) const;
    // 记录本对象是否已完成初始化，防止再次修改几何配置。
    bool had_been_initialized{false};
};

} // namespace map_data
