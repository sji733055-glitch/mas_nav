#pragma once

#include "config.hpp"
#include "map_data/local_map/raycast.hpp"
#include "map_data/local_map/slidmap.hpp"
#include "map_data/type_utils.hpp"
#include <cstdint>
#include <mutex>
#include <queue>
#include <vector>

namespace map_data {

// 三维概率地图的基础存储：滑窗复用槽位时，将旧占据恢复为未知。
class ProbMap : public SlidingMap {
public:
    ProbMap() = default;
    void initProbMap();
    // 本帧至少有一个体素收到命中或空闲观测时返回 true。
    bool updateProbMap(
        const PointCloud& cloud, const Vec3f& sensor_pos, const Vec3f& map_center_pos);

protected:
    void resetLocalMap() override;
    void resetCell(const int& hash_id) override;

    LocalMapConfig::Config cfg_;

    struct RaycastData {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        RayCaster raycaster;
        std::queue<Vec3i> update_cache_id_g;
        std::vector<uint16_t> hit_cnt;
        std::vector<uint16_t> miss_cnt;
        int batch_update_counter{0};
        Vec3f cache_box_max, cache_box_min, local_update_box_max, local_update_box_min;
        std::mutex raycast_range_mtx;
    } raycast_data_;
    // 保存占据 log-odds；0 表示尚无观测证据（概率为 0.5）。
    std::vector<float> occupancy_buffer_;
    // 首次有效更新及清图后需要将窗口对齐到传入的地图中心。
    bool map_empty_{true};
    //全量刷新标志
    bool full_layer_refresh_required_{true};
    // 脏列标记队列
    std::vector<uint8_t> dirty_column_flags_;
    std::vector<int> dirty_column_ids_;

    // 并行更新时的buffer
    struct RaycastLocalBuffer {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        vec_E<Vec3i> hit_ids;
        vec_E<Vec3i> miss_ids;
    };
    void updateLocalBox(const Vec3f& cur_odom);
    // 击中更新
    void hitPointUpdate(const Vec3f& pos, const int& hash_id, const int& hit_num);
    // 未击中更新
    void missPointUpdate(const Vec3f& pos, const int& hash_id, const int& hit_num);
    //射线投影处理
    void raycastProcessParallel(const PointCloud& input_cloud, const Vec3f& cur_odom);
    //概率格子判断
    GridType classifyProb(const float& prob) const;
    //标记脏列
    void markDirtyColumn(const Vec3i& id_g);
    //标记所有脏列
    void markAllDirtyColumns();

    bool isKnownFree(const double& prob) const {
        return prob < cfg_.l_free;
    }

    bool isOccupied(const double& prob) const {
        return prob >= cfg_.l_occ;
    }

    bool isUnknown(const double& prob) const {
        return prob >= cfg_.l_free && prob < cfg_.l_occ;
    }
    //将缓存中的更新应用到概率地图中
    void probabilisticMapFromCache();
    //更新格子运行次数与击中次数，并入队
    void insertUpdateCandidate(const Vec3i& id_g, bool is_hit);
};

} // namespace map_data
