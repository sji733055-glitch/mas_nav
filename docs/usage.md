# 导航使用说明

以下路径均相对仓库根目录 `mas_nav/`。当前仅启用有图导航（`prior`）。`nav_executor` 直接订阅 `map_server/msg/GridMap` 的全局图和局部图。地图服务和执行器均无需 ROGMap 或地图转换节点。

## 编译与启动

在仓库根目录一键增量编译并启动（默认打开 RViz、启用底盘串口；需完整先验地图）：

```bash
./build_and_run.sh
# 仅观察，不输出到底盘
./build_and_run.sh use_nav_serial:=False
# 仅编译；默认每包 2 线程，可按内存情况调整
./build_and_run.sh --build-only --jobs 4
```

脚本自动加载 ROS Jazzy 和本次构建环境，编译失败即停止，不启动导航。默认使用源码中的地图清单和配置；可追加任意 `参数:=值`，如 `map_source:=prior`、`use_rviz:=False`。脚本可从任意目录调用；其他 ROS 环境可用 `ROS_SETUP=/opt/ros/<版本>/setup.bash` 指定。若无 sudo 环境把系统开发包解压到 `build/clangd-deps/`，脚本也会自动加入该依赖前缀。

手动执行等效步骤（使用安装目录配置）：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to mas2027_nav_bringup --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch mas2027_nav_bringup nav_executor_launch.py use_rviz:=True
```

默认启用底盘串口，仅观察时加 `use_nav_serial:=False`。在 RViz 中用 2D Goal Pose 下发 `map` 目标。`/goal_pose` 也接受 `odom` 目标，收到时会转换到 `map`。

启动默认读取安装目录中的配置。调试源码参数时，可直接指定配置路径，修改 YAML 后重启即可，无需为 YAML 改动重新编译：

```bash
ros2 launch mas2027_nav_bringup nav_executor_launch.py \
  navigation_config:="$PWD/mas2027_nav_bringup/config/navigation_map.yaml" \
  config_dir:="$PWD/mas2027_nav_executor/config" \
  map_config_dir:="$PWD/mas2027_perception/map_server/config" use_rviz:=True
```

程序改动需要重新编译。`navigation_config` 管模式、定位 PCD 和日志；`config_dir` 管执行器的三份参数，`map_config_dir` 管地图服务的 `params.yaml`，其中直接选择全局 msgpack。启动日志打印本次采用的配置、模式和地图绝对路径。

仅启动地图服务和 RViz 查看环境时，可单独运行以下命令。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select map_server
source install/setup.bash
ros2 launch map_server view_global_map.launch.py
```

该入口运行地图节点、RViz 和一条查看用的静态参考变换，固定坐标系为 `map`。参考变换只定义同原点的 `map_server_view_reference` 子坐标系，不提供机器人定位。其他参数文件可用 `params_file:=/绝对路径/params.yaml` 指定，地图坐标系变化时同时设置 `fixed_frame:=对应坐标系`。关闭 RViz 会一并停止该入口启动的地图节点和参考变换。开启 RViz 时，独立的 `grid_map_view` 将原始占据值转换为 `/grid_map_view/global` 和 `/grid_map_view/local` 上的 `OccupancyGrid` 供显示。规划和跟踪始终直接使用 `GridMap`。

## 比赛地图仿真

先编译本仓库，并确保相邻的 `../../simulation/mas_nav_sim` 及机器人模型已安装。脚本从维护的仿真安装目录读取 Gazebo 插件与模型，导航节点、地图节点及参数使用本仓库 `install/`。可用 `MAS_NAV_SIM_INSTALL` 指定仿真安装目录。

```bash
./tools/run_navigation_sim.sh gui:=false rviz:=false x:=3.4 y:=9.5 yaw:=0.0
```

脚本启动 `rmuc_2025`、仿真里程计、点云、静态单位变换 `map → odom` 和导航，不启动串口或实车定位。它从赛场碰撞网格生成 5 cm 分辨率的平地先验图，仅保留平地通行区域。局部投影按仿真地面上方 0.07～0.48 m 设置。地图和运行记录保存在 `.scratch/navigation-sim-*/`，可用 `MAS_NAV_SIM_RUN_DIR` 指定新目录。实验室地图不变。

另开终端加载本仓库环境。仿真默认使用域 73，可在启动前通过 `MAS_NAV_SIM_DOMAIN_ID` 修改。以下脚本在默认出生点向前发送 2.1 m 的相对目标，检查地图更新、已接纳轨迹、移动和停车。打开 RViz 时，可按需勾选 Global Occupancy 和 Local Occupancy。

```bash
source install/setup.bash
export ROS_DOMAIN_ID=${MAS_NAV_SIM_DOMAIN_ID:-73}
python3 ../../simulation/mas_nav_sim/scripts/smoke_navigation.py --dx 2.1 --frame map --wait-for-recorder
```

启动脚本默认记录全局图、目标、里程计、轨迹和指令。需要逐帧检查局部图时，启动前设置 `MAS_NAV_SIM_RECORD_LOCAL_MAP=1`，录包会占用更多磁盘空间。`--wait-for-recorder` 等到执行器和录包器都已订阅目标再发送，单独启动仿真且未录包时省略该选项。

## 地图输入与导航流程

实车入口由 LIO 提供点云和里程计，先验定位提供 `map` 与 `odom` 的变换。`/map_server` 加载全局地图，并用 `LocalMap` 更新局部概率地图、二维投影和 ESDF。`map_source:=online` 会在启动前报错。

地图服务使用 `rclcpp::QoS(1).reliable().transient_local()` 发布地图。只要地图节点仍在运行，晚启动或重启的订阅者使用相同的 QoS 就能收到最近一帧。默认的 `Volatile` 订阅者只能收到订阅之后发布的消息。

| Topic | 类型 | 内容 |
| --- | --- | --- |
| `/global_map` | `map_server/msg/GridMap` | 静态全局图：几何、占据、ESDF 和地形标签；坐标系默认 `map` |
| `/local_map` | `map_server/msg/GridMap` | 局部滑窗：几何、占据和 ESDF；坐标系默认 `odom`，地形标签数组为空 |

占据值为 -1 未知、0 自由、100 障碍，数组均按 `y * width + x` 行优先排列，ESDF 单位为米。全局图在节点初始化完成后只发布一次，`header.stamp` 为地图加载时间，`revision` 为 1。修改地图文件后需重启地图服务。可用以下命令读取缓存的全局图消息头。

```bash
ros2 topic echo /global_map map_server/msg/GridMap \
  --qos-reliability reliable --qos-durability transient_local --qos-depth 1 --once --field header
```

局部图随有效观测发布，`header.stamp` 保留点云观测时间，`source_id` 在节点运行期间不变，`revision` 从 1 逐帧递增。滑窗移动后的原点取自当前局部网格，局部 ESDF 将未知格按障碍处理。

全局搜索在 `map` 中使用原始占据和地图服务提供的 `esdf_m`。SMAC 通过 `planner.smac_2d.esdf_weight/esdf_decay/esdf_max_cost` 调整近墙代价，`minimum_clearance`（默认 0.27 m）控制搜索净空。`planner.use_smac: false` 选择八邻域波前搜索。

局部图的有效期由 `node.local_map_timeout_s`（默认 0.5 s）控制，按观测时间判断。重复、乱序或迟到的旧图不能刷新有效期。地图缺失、损坏、过期或缺少坐标变换时不接纳新目标，并输出零平移。更换地图来源或更新全局图后，旧轨迹失效。静态全局图无需周期性重发。

执行器通过 `MapManager` 固定每次规划和控制使用的地图与双向变换。全局路径保留在 `map`，每次局部规划时按当前变换投到 `odom`。MINCO 使用先验硬约束及局部未知覆盖，MPC 软避障及最终指令检查同时考虑实时局部障碍。

任务管理器接纳目标并派发异步规划请求，新目标会取代旧目标。控制回调只使用与当前任务和地图匹配、且仍在有效期内的已接纳结果。只有已接纳轨迹能为下一次局部优化提供初值。`node.planner_frequency` 控制轨迹采样频率，`planner.minco_optimizer.replan_period_s` 控制局部重规划周期，`node.control_rate_hz` 控制命令频率。

`/cmd_vel` 的 `linear.x/y` 和 `/nav_executor/chassis_cmd` 的 `vx/vy` 始终使用随雷达一起旋转的 **`base_link`**。MPC 和碰撞检查在 `odom` 中计算，每个控制周期按当前 `base_link` 航向转换一次。`/cmd_vel` 的类型是 `Twist`，本身不带坐标系字段。两个话题共用同一组平移速度，旧参数 `node.output_in_body_frame` 已移除。

导航要求 `/Odometry.child_frame_id` 为 `base_link`。不匹配时 `check_ready` 返回 `odom_child_frame_mismatch`，执行器输出零速。底盘模式由 `node.chassis_mode` 指定（默认 4），平移合速度上限为 `node.max_speed`（默认 3.0 m/s），加速度上限为 `node.max_acceleration`（默认 4.0 m/s²）。

## 地图放哪里

导航 msgpack 放在 `mas2027_perception/map_server/maps/`，由同包的 `config/params.yaml` 选择：

```yaml
/**:
  ros__parameters:
    global_map:
      nav_map_path: maps/lab_map_20260921_211523_terrain.msgpack
```

相对路径始终相对 `map_server` 安装后的 share 目录，与进程工作目录、参数文件所在目录无关；单独运行地图节点也使用相同规则。构建时将包内 `maps/` 安装到 share 目录，新增或修改包内地图后需重新构建。使用绝对路径可直接加载外部 msgpack，启动器不会覆盖此参数。

定位 PCD 仍放在 `mas2027_nav_bringup/pcd/`，由 `navigation_map.yaml` 选择。两处须选择同一场地、坐标一致的地图。也可将地图放到外部目录，例如：

```text
/data/navigation/maps/lab/
  lab.pcd
  lab_terrain.msgpack
```

`map_server/config/params.yaml` 中设置 `global_map.nav_map_path: /data/navigation/maps/lab/lab_terrain.msgpack`；`navigation_map.yaml` 对应配置：

```yaml
map_source: prior
map_root: /data/navigation/maps/lab
log_dir: ~/.local/state/mas_nav
map_files:
  localization_pcd: lab.pcd
```

`map_root` 的相对路径以 `navigation_map.yaml` 所在目录为基准；定位 PCD 文件名相对 `map_root`，也支持绝对路径和 `~`。全局导航仅加载一个 msgpack，不读取地图 YAML 或 PGM；定位 PCD 独立供定位节点使用。启动前检查两个文件存在，外部文件不会复制进 `install/`。旧清单中的 `terrain_msgpack` 需移到地图服务参数，保留旧键会在启动前报错。

全局地图类加载的 msgpack 根对象是映射：`width`、`height`、`resolution`、`origin_x`、`origin_y`、`origin_theta` 和行优先的 `terrain` 数组为必填。原点使用三个独立标量：x、y 的单位为米，theta 表示 yaw，单位为弧度。当前几何只支持轴对齐地图，theta 必须为有限的 0，非零旋转会被拒绝。包内地图已转换为该格式并保留原坐标；外部旧地图需将 `origin` 数组拆成三个字段，原来未提供原点的地图填写三个 0，不能再依赖旁边的 YAML。

地形编码仅接受 0、1、2、3；包内地图已使用新编号，外部旧地图需将坡面 5、隧道 6 分别转换为 2、3；起伏路段标签 7 已移除，读取时作为非法标签拒绝。当前全局地图类根据地形生成占据和 ESDF，不要求方向数组；需要地形方向数据时，`direction` 使用 HW Sentry 格式，每个栅格一个 `uint8` 角度值。

默认 `map_root: ..` 指向 bringup 包根目录。构建时仅将清单选中的包内定位 PCD 安装到 bringup 的 share 目录；导航地图由 `map_server` 自己安装和加载。

## 修改哪个参数文件

执行器用 `include/mas2027_nav_executor/config.hpp` 中的 `loadFromRosNode(node, prefix)` 按前缀加载和校验参数。`/nav_executor` 加载 `node.*`、`mpc.*`，`/nav_executor_planner` 加载 `planner.*`。三份 YAML 位于 `mas2027_nav_executor/config/`，地图配置位于 `mas2027_perception/map_server/config/params.yaml`。`node.*` 和 `mpc.*` 为启动参数。修改 YAML 后重启，安装目录中的副本需重新编译安装。

底盘接口 `ChassisCommand` 保留 `header`，控制字段为 `float32 vx`、`float32 vy`、`float32 w` 和 `uint8 mode`。`vx/vy` 单位为 m/s，`w` 为绕 +Z 逆时针为正的角速度（rad/s），与 `/cmd_vel.angular.z` 相同；`mode` 使用 `node.chassis_mode`。等待输入或安全检查失败时输出零速度。CDC1 下发帧为 16 字节：`0xB5 + vx/vy/w`（三个小端 IEEE-754 float32）`+ mode`（uint8）`+ CRC16`（小端，初值 0xFFFF，多项式 0x8408）。无新指令、指令超过 300 ms 或速度含非有限值时，三个速度及模式均置零。下位机需同步采用此字段布局和角速度单位。

| 文件 | 内容 |
| --- | --- |
| `node_params.yaml` | 话题、坐标系、频率、超时，以及固定底盘模式和平地运动上限 |
| `params.yaml`（地图服务） | 全局地图路径与发布参数；局部地图输入和发布话题、坐标系、雷达外参、滑窗、射线和投影参数 |
| `planner_params.yaml` | 先验全局搜索、MINCO 和常规近场恢复 |
| `mpc_params.yaml` | 跟踪控制的约束、预测窗口与权重 |

`global_map.nav_map_path` 指定 msgpack，相对路径按 `map_server` 安装 share 目录解析。联合启动时，全局和局部图的 `map_pub_topic`、`frame_id` 同时决定发布端和订阅端的设置。单独启动执行器时使用 `node.topics.global_map_sub`、`node.topics.local_map_sub` 和 `node.frames.map/odom`，需与地图服务一致。启动器拒绝旧参数 `planner.rog_map.*`、`planner.online_global_map.*`、`maps.*`。

本帧至少有一个体素收到命中或空闲观测时，即使二维占据状态未变，也会发布局部图并递增 `revision`。仅移动滑窗或没有有效观测时不发布，地图时间戳和版本保持不变。

局部地图采用滑窗模式。`map_size` 是以米计的完整尺寸，`resolution` 是每格米数，实际尺寸按奇数格对齐。当前 YAML 使用 `[10.0, 10.0, 2.0]` 米、0.1 米/格，保留多层高度供投影分类。滑动时保留重叠区域，清理移出区域。

`local_map.cloud_topic` / `odom_topic` 默认 `/cloud_registered_full` / `/Odometry`；`frame_id` 默认 `odom`，输入点云及里程计 pose 均须在此坐标系中，里程计 `child_frame_id` 须等于 `base_frame`（默认 `base_link`）。节点缓存最近 `odom_buffer_size` 条里程计（默认 200，至少 1），按点云时间选择最近位姿，时间差超过 `odom_max_time_diff_s`（默认 0.02 秒，必须有限且大于 0）时丢弃点云。匹配与去重使用整数纳秒，恰好等于阈值时保留观测。`sensor_offset` 是雷达原点在底盘坐标系中的平移（米），YAML 按当前 URDF 填入 `[0.0156, -0.1978, 0.1100]`；安装位置变化时同步修改。滑窗中心使用底盘位置，射线起点使用底盘位置加旋转后的雷达偏移；已在 `odom` 中的点云不再施加该位姿变换。

`updateProbMap()` 在首次有效更新或清图后将窗口对齐到传入的地图中心；中心越出窗口时立即滑动、全量标脏并跳过该帧点云。其余帧在中心格变化且位移超过 `map_sliding.threshold` 时滑动；负阈值（默认 -1）按 0 处理，表示跨格即可跟随，不代表关闭滑窗。点云、传感器位置和地图中心须使用同一地图坐标系；高度无效或传感器落在滑窗外时不处理射线。射线使用窗口外沿裁剪，只有未被高度、距离或窗口边界截断的真实终点才提供占据命中，截断射线仅提供沿途空闲证据。

使用 `LocalMap` 模块时，通过 `Config::loadFromRosNode()` 加载 `<prefix>.projection.*` 参数，再调用 `initLocalMap(config)`。`projection.z_min` / `projection.z_max` 配置地图坐标系中的投影扫描高度范围，默认 -0.25 / 0.25 米，必须为有限值且满足 `z_min < z_max`；扫描包含两端高度所在的体素层，并与当前滑窗高度范围取交集。投影按以下顺序分类，高度差单位为米，垂直占据比例取值为 0～1。

1. 已观测体素少于 `min_observed_voxels` 时判为未知。
2. 无占据体素，或占据高度差不超过 `surface_height_delta_max` 时判为自由。
3. 高度差达到 `wall_height_delta_min` 且比例达到 `wall_occupancy_ratio_min` 时判为墙体障碍。
4. 高度差在 `tunnel_height_delta_min` 到 `tunnel_height_delta_max` 之间（含边界），且比例不超过 `tunnel_occupancy_ratio_max` 时按空心隧道判为自由，其余占据列判为障碍。

局部模块的 `Config` 以调用方传入的前缀加载射线参数（例如 `local_map`）：`intensity_thresh` 默认 -1（不大于 0 时关闭强度过滤），`point_filt_num` 默认 2（每 N 个点处理一个），`raycasting.num_threads` 默认 4；抽样间隔和线程数不大于 0 时修正为 1。`raycasting.ray_range` 默认 `[0.3, 10.0]` 米，必须是两个有限值且满足 `0 <= min < max`，距离平方自动计算，超出表示范围时报错。`raycasting.local_update_box` 是更新盒完整尺寸 `[x, y, z]`（米），默认 `[999.0, 999.0, 999.0]`；各轴须有限且非负，按分辨率换算为半窗口格数并对齐到奇数格，某轴为 0 时保留一层。调用 `updateLocalBox()` 后，该盒再与当前滑窗取交集；超出格数或米制表示范围时报错。`virtual_ground_height` / `virtual_ceil_height` 默认 -0.80 / 1.80 米，必须有限且地面低于天花板；它们与投影扫描高度均为 `local_map.frame_id` 中的绝对高度。

雷达/LIO 参数在 `mas2027_nav_bringup/config/small_point_lio_params.yaml`；先验定位算法参数在 `mas2027_perception/Localization/odom_localizer/config/params.yaml`。启动器按固定文件清单加载，额外放入的 YAML 不会自动覆盖参数；清单内重复定义同一参数会在启动前报错。命令行 `normal_mode`、`output_topic` 仅在显式填写时覆盖 YAML，分别对应 `node.chassis_mode`、`node.topics.cmd_vel_pub`。

## 避障调参

全局地图类使用地形标签构建占据和 ESDF，坡面与隧道当前视为可通行区域。MINCO 与执行器按平地工作，不执行地形方向约束。

`mpc_params.yaml` 的 `mpc.obstacle_cost` 控制动态障碍软代价：`enable` 开关，`weight` 为距离不足平方项的权重，`clearance` 为车体中心到障碍的期望距离（默认 0.55 m），`iterations` 为局部二次优化次数（1～5，默认 3），`trust_radius` 为每次优化的预测位置变化上限（每轴，默认 0.25 m）。优先调 `clearance` 再调 `weight`；更大的权重会让 MPC 更愿意偏离参考轨迹或减速。它使用距离与梯度，遇到对称障碍中心时采样两侧寻找方向，无法可靠查询时停车。当前接口只提供当前障碍快照，在整个 MPC 预测窗内复用，尚不预测移动物体的未来位置。

软代价不保证满足硬净空：最终指令仍经过原有净空、近障制动和地图时效检查。减小软权重或关闭软代价不会关闭这些检查；无安全指令时仍输出零平移。控制日志 `MPC obstacle cost` 报告迭代次数、优化后代价和预测点的最小距离。

搜索净空和执行净空需分别配置。当前 YAML 显式启用 `planner.corridor.allow_undersized_clearance`，轨迹与指令按 `planner.minco_optimizer.collision_dist` 扣除 ESDF 余量后的门槛为 0.26 m，低于旋转外廓半径与额外余量之和 0.352 m。实车使用前应按车体尺寸复核。可在 `/nav_executor_planner` 在线调整 `planner.smac_2d.*` 以及 MINCO 的速度、加速度上限与各项惩罚权重。更换搜索算法需要重启。

## 查看状态

导航主节点输出 `/cmd_vel` 和 `/nav_executor/chassis_cmd`。`/opt_path`（`node.topics.trajectory_pub`）仅发布已接纳的轨迹供观察，外部发布同名消息不会改变活动任务。

```bash
ros2 service call /nav_executor/check_ready std_srvs/srv/Trigger '{}'
ros2 param get /nav_executor node.map_source
ros2 param get /map_server global_map.nav_map_path
ros2 param get /nav_executor node.local_map_timeout_s
ros2 param get /nav_executor_planner planner.smac_2d.minimum_clearance
ros2 topic hz /local_map
ros2 topic hz /Odometry
ros2 topic hz /cloud_registered_full
```

`check_ready` 只检查执行器当前的地图、TF、里程计和起点覆盖，不会下发目标。目标自身还需位于全局可通行区域。出现 `local_map_stale` 时检查点云与里程计时间差及局部图观测时间。出现 `tf_unavailable` 时检查 `map → odom` 变换，出现 `clearance` 时检查净空。
