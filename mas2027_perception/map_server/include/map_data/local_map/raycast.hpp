#pragma once

#include "map_data/math.hpp"

namespace map_data {

class RayCaster {
public:
    explicit RayCaster() = default;
    ~RayCaster() = default;

    void setResolution(const double& resolution);
    bool setInput(const Vec3f& start, const Vec3f& end);
    bool step(Vec3f& ray_pt);

    void posToIndex(const double d, int& id) const;
    void indexToPos(const int& id, double& d) const;

private:
    //分辨率
    double resolution_{-1};
    //是否是射线的第一个点
    bool first_point{true};
    //起点pos
    double start_x_d_, start_y_d_, start_z_d_;
    //终点pos
    double end_x_d_, end_y_d_, end_z_d_;
    //到下一个栅格边界的距离
    double t_to_bound_x_, t_to_bound_y_, t_to_bound_z_;
    //射线在每个方向的扩展方向（1,0,-1）方向
    int expand_dir_x_, expand_dir_y_, expand_dir_z_;
    //终点索引
    int end_x_i_, end_y_i_, end_z_i_;
    //起点索引
    int start_x_i_, start_y_i_, start_z_i_;
    //当前射线经过体素索引
    int cur_ray_pt_id_x_, cur_ray_pt_id_y_, cur_ray_pt_id_z_;
    //在每一个轴上前进一个栅格边界时，射线前进的距离
    double t_when_step_x_, t_when_step_y_, t_when_step_z_;
    //步数
    int step_num_{0};
};

} // namespace map_data
