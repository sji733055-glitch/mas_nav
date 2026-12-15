#include "map_data/local_map/raycast.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace map_data {

void RayCaster::setResolution(const double& resolution) {
    resolution_ = resolution;
}
//位置转索引
void RayCaster::posToIndex(const double d, int& id) const {
    id = std::floor((d / resolution_));
}
//索引转位置
void RayCaster::indexToPos(const int& id, double& d) const {
    d = (id + 0.5) * resolution_;
}

bool RayCaster::setInput(const Vec3f& start, const Vec3f& end) {
    if (resolution_ < 0) {
        throw std::runtime_error(" -- [RayCaster] Resolution is not set!");
    }
    //获取输入的起点和终点坐标
    start_x_d_ = start.x();
    start_y_d_ = start.y();
    start_z_d_ = start.z();

    end_x_d_ = end.x();
    end_y_d_ = end.y();
    end_z_d_ = end.z();
    //将起点和终点坐标转换为索引
    posToIndex(start_x_d_, start_x_i_);
    posToIndex(start_y_d_, start_y_i_);
    posToIndex(start_z_d_, start_z_i_);

    posToIndex(end_x_d_, end_x_i_);
    posToIndex(end_y_d_, end_y_i_);
    posToIndex(end_z_d_, end_z_i_);
    //计算射线在每个轴上的增量
    int delta_X = end_x_i_ - start_x_i_;
    int delta_Y = end_y_i_ - start_y_i_;
    int delta_Z = end_z_i_ - start_z_i_;

    cur_ray_pt_id_x_ = start_x_i_;
    cur_ray_pt_id_y_ = start_y_i_;
    cur_ray_pt_id_z_ = start_z_i_;

    //计算射线在每个方向的扩展方向（1,0,-1）方向
    expand_dir_x_ = static_cast<int>(signum(static_cast<int>(delta_X)));
    expand_dir_y_ = static_cast<int>(signum(static_cast<int>(delta_Y)));
    expand_dir_z_ = static_cast<int>(signum(static_cast<int>(delta_Z)));
    if (expand_dir_x_ == 0 && expand_dir_y_ == 0 && expand_dir_z_ == 0) {
        return false;
    }
    //计算射线在每个轴上的投影长度
    double dis_x_over_t, dis_y_over_t, dis_z_over_t, t_max;
    dis_x_over_t = std::abs(end_x_d_ - start_x_d_);
    dis_y_over_t = std::abs(end_y_d_ - start_y_d_);
    dis_z_over_t = std::abs(end_z_d_ - start_z_d_);

    t_max = sqrt(
        dis_x_over_t * dis_x_over_t + dis_y_over_t * dis_y_over_t + dis_z_over_t * dis_z_over_t);
    //归一化（轴上投影除以射线总长）=> 计算沿着射线前进1m各轴的变化量
    dis_x_over_t /= t_max;
    dis_y_over_t /= t_max;
    dis_z_over_t /= t_max;

    //计算每个轴上前进一个栅格需要射线上前进的距离（固定距离）
    t_when_step_x_ = expand_dir_x_ == 0 ? std::numeric_limits<double>::max()
                                        : std::abs(resolution_ / dis_x_over_t);
    t_when_step_y_ = expand_dir_y_ == 0 ? std::numeric_limits<double>::max()
                                        : std::abs(resolution_ / dis_y_over_t);
    t_when_step_z_ = expand_dir_z_ == 0 ? std::numeric_limits<double>::max()
                                        : std::abs(resolution_ / dis_z_over_t);
    //索引再转换为距离
    double start_grid_center_x, start_grid_center_y, start_grid_center_z;
    indexToPos(start_x_i_, start_grid_center_x);
    indexToPos(start_y_i_, start_grid_center_y);
    indexToPos(start_z_i_, start_grid_center_z);
    //计算射线在每个轴上到达下一个栅格边界的距离
    double next_bound_x, next_bound_y, next_bound_z;
    next_bound_x = start_grid_center_x + expand_dir_x_ * resolution_ * 0.5;
    next_bound_y = start_grid_center_y + expand_dir_y_ * resolution_ * 0.5;
    next_bound_z = start_grid_center_z + expand_dir_z_ * resolution_ * 0.5;
    //计算射线在每个轴上到达下一个栅格边界时射线上前进的距离（不固定）
    t_to_bound_x_ = expand_dir_x_ == 0 ? std::numeric_limits<double>::max()
                                       : std::fabs(next_bound_x - start_x_d_) / dis_x_over_t;
    t_to_bound_y_ = expand_dir_y_ == 0 ? std::numeric_limits<double>::max()
                                       : std::fabs(next_bound_y - start_y_d_) / dis_y_over_t;
    t_to_bound_z_ = expand_dir_z_ == 0 ? std::numeric_limits<double>::max()
                                       : std::fabs(next_bound_z - start_z_d_) / dis_z_over_t;

    step_num_ = 0;
    first_point = true;
    return true;

    return true;
}

bool RayCaster::step(Vec3f& ray_pt) {
    step_num_++;
    indexToPos(cur_ray_pt_id_x_, ray_pt.x());
    indexToPos(cur_ray_pt_id_y_, ray_pt.y());
    indexToPos(cur_ray_pt_id_z_, ray_pt.z());
    //如果当前点已经到达终点，则返回false，表示射线遍历结束
    if (cur_ray_pt_id_x_ == end_x_i_ && cur_ray_pt_id_y_ == end_y_i_ &&
        cur_ray_pt_id_z_ == end_z_i_) {
        return false;
    }

    // 根据此时射线上的点，计算到下一个栅格边界的距离，选择最小的那个方向前进，最终筛选出所有射线经过的体素坐标索引
    if (t_to_bound_x_ < t_to_bound_y_) {
        if (t_to_bound_x_ < t_to_bound_z_) {
            //x轴为前进最短距离
            cur_ray_pt_id_x_ += expand_dir_x_;
            t_to_bound_x_ += t_when_step_x_;
        } else {
            //z为前进最短距离
            cur_ray_pt_id_z_ += expand_dir_z_;
            t_to_bound_z_ += t_when_step_z_;
        }
    } else {
        if (t_to_bound_y_ < t_to_bound_z_) {
            //y轴为前进最短距离
            cur_ray_pt_id_y_ += expand_dir_y_;
            t_to_bound_y_ += t_when_step_y_;
        } else {
            //z为前进最短距离
            cur_ray_pt_id_z_ += expand_dir_z_;
            t_to_bound_z_ += t_when_step_z_;
        }
    }
    //不到终点维持循环
    return true;
}

} // namespace map_data
