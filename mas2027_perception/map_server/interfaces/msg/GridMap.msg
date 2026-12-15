std_msgs/Header header

uint64 source_id
uint64 revision

uint32 width
uint32 height
float64 resolution

float64 origin_x
float64 origin_y
float64 origin_theta

# -1 未知，0 自由，100 障碍。
int8[] occupancy

# 格中心有符号距离，单位米。
float64[] esdf_m

uint8 TERRAIN_FREE=0
uint8 TERRAIN_OBSTACLE=1
uint8 TERRAIN_SLOPE=2
uint8 TERRAIN_TUNNEL=3

# 可选地形标签，与 occupancy 对齐；局部图不提供地形标签，数组为空。
uint8[] terrain_labels
