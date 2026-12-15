# ROGMap

维护局部三维概率占据、二维柱投影、可选距离场和只读查询快照。ROS 接入层由地图服务持有，接收点云与里程计，并在后台线程中更新地图。

使用、配置与调参统一见[导航使用说明](../../docs/usage.md)。本包不创建可视化发布器；地图服务发布 `/local_cost_map` 供导航和 RViz 使用。

代码入口：

- [ROS 接入与更新线程](include/rog_map_ros/rog_map_ros2.hpp)
- [整帧地图更新](src/rog_map/rog_map.cpp)
- [概率占据与射线处理](src/rog_map/prob_map.cpp)
- [二维柱分类](src/rog_map/projection_layer.cpp)
- [二维距离场](src/rog_map/field_layer.cpp)
- [只读快照查询](src/rog_map/query_adapter.cpp)
