# MAS 2027 原生导航

ROS 2 Jazzy 有图导航。实车与比赛地图仿真共用 `map_server` 和 `nav_executor`。
启动、参数、换图、调参与运行检查见[导航使用说明](docs/usage.md)。

LIO 前端为 **Small Point-LIO，时间与空间自适应固定启用，无切换参数**。
双雷达驱动、全局定位和规划控制沿用现有组件，前端提供 `/Odometry`
和 `/cloud_registered_full`，动态 TF 仍由 `tf_maintainer` 唯一发布。

## 组件职责

| 组件 | 职责（输入 → 输出） |
|---|---|
| `mid360_driver` | 双 MID360 驱动内融合到参考雷达系 → `/mid360_driver/lidar`、`/mid360_driver/imu` |
| `small_point_lio` | 融合点云 + IMU → `/Odometry`、完整去畸变点云 |
| `odom_localizer` | 使用定位 PCD 进行 GICP 先验定位 → `/tf_maintainer/map_to_odom` |
| `tf_maintainer` | 实车动态 TF 发布者，维护 `map → odom → base_link` |
| [map_server](mas2027_perception/map_server/) | 先验 msgpack → `/global_map`，点云与里程计 → `/local_map` |
| [nav_executor](mas2027_nav_executor/) | 两张地图、TF、里程计和目标 → `/opt_path`、`/cmd_vel`、`/nav_executor/chassis_cmd` |
| `nav_serial_bridge`（可选） | 消费 `/nav_executor/chassis_cmd` → CDC1 导航专用串口 |
| `robot_state_publisher` | URDF → 车体 / 雷达外参 |

## 导航执行器

[节点入口](mas2027_nav_executor/src/nav_executor_node.cpp) 负责 ROS 通信和组件装配。
[config.hpp](mas2027_nav_executor/include/mas2027_nav_executor/config.hpp) 按 `node`、`mpc`、`planner` 前缀加载配置。

| 模块 | 职责 |
|---|---|
| [MapManager](mas2027_nav_executor/src/environment/) | 接收原生 `GridMap`，校验来源、版本和观测时间，为规划与控制提供地图和坐标变换 |
| [TaskManager](mas2027_nav_executor/src/task_manager/) | 接纳或抢占目标，调度重规划，剔除旧任务和失效地图对应的规划结果 |
| [PathPlanner](mas2027_nav_executor/src/path_planner/) | 在 `map` 中搜索全局路径，在 `odom` 中生成并校验 MINCO 局部轨迹 |
| [PathExecutor](mas2027_nav_executor/src/path_executor/) | 跟踪已接纳轨迹，检查 MPC 指令，按随雷达旋转的 `base_link` 输出速度 |

全局图在初始化后发布一次，局部图随有效观测发布。执行器直接使用两张图的占据和 ESDF，
无需 ROGMap。RViz 使用独立的 `grid_map_view` 显示占据栅格。
当前只启用有先验地图的平地导航。实车定位依赖同场地的定位 PCD，比赛仿真使用单位变换 `map → odom`。

## 开发环境

编译入口和依赖前缀见[编译与启动](docs/usage.md#编译与启动)。

额外系统库：`ros-jazzy-rmw-cyclonedds-cpp libdw-dev libomp-dev python3-pip`。

### 代码跳转（clangd）

在仓库根目录打开编辑器，安装推荐的 clangd 扩展和与 clangd 主版本一致的 OpenMP 开发头文件
（本机 `clangd --version` 为 18，对应 `sudo apt install libomp-18-dev`）。
无 sudo 的环境可以在仓库根目录把开发包解压到忽略目录，脚本会自动使用本地 OpenMP 头文件：

```bash
mkdir -p build/clangd-deps
(cd build/clangd-deps && apt-get download libomp-18-dev)
for deb in build/clangd-deps/libomp-18-dev_*.deb; do
  dpkg-deb -x "$deb" build/clangd-deps
done
```

脚本也会把该目录的 `usr`、`opt/ros/jazzy` 加入 CMake 查找路径；本机缺失的
`libmsgpack-cxx-dev`、`ros-jazzy-pcl-ros` 已按同样方式下载并解压。
首次使用需先构建依赖，生成 ROS 消息头文件。随后执行：

```bash
bash tools/gen_compile_commands.sh
# 如果部分包使用单独的构建目录，将其一起合并；后面的目录优先：
bash tools/gen_compile_commands.sh build-adaptive
```

脚本跳过尚未完成配置的包（会输出提示），重新 configure 已有包，启用 `CMAKE_EXPORT_COMPILE_COMMANDS=ON`，不编译或安装目标；
依赖仓库 `install/` 中已构建的包。合并结果位于 `build/compile_commands.json`，
根目录的 `compile_commands.json` 软链供编辑器查找。生成文件和本机编辑器配置不提交。
额外构建目录只在实际存在且需要时传入。如需显式指定 clangd 的编译库位置，可在本地
创建根目录 `.clangd`（已有配置时只合并以下字段）：

```yaml
CompileFlags:
  CompilationDatabase: build
```

**新增/删除源文件、切分支、修改 `CMakeLists.txt` 或切换构建目录后重新运行脚本。**
完成后在 VS Code 执行 `clangd: Restart language server`，等待后台索引，使用 F12 跳转定义、
Shift+F12 查找引用。可脱离编辑器检查文件，例如：

```bash
clangd --check=mas2027_nav_executor/src/nav_executor_node.cpp
```

日志应显示从本仓库 `build/compile_commands.json` 加载编译命令。若显示 `Generic fallback command`
或命令来自其他源文件，检查是否漏合并对应包；若缺少 ROS 生成消息头，先构建并安装依赖包再生成编译库。
OpenMP 头文件应使用 LLVM 配套版本，避免把 GCC 的整个内部 include 目录加入 clangd。

## 串口联调

`use_nav_serial` 默认 `True`，通过 CDC1 发送 `vx`、`vy`、小 yaw ref 和请求标志；只想观察导航时置
`False`。导航桥默认读取 USB 接口自身的 `iInterface`，仅连接字符串为 `PCCOMM-NAV` 的
CDC 串口，不依赖 `/dev/ttyACM*` 编号、`if02` 顺序或设备产品名称；
`nav_serial_device` 可显式指定串口路径。RViz 的 2D Goal Pose 发到 `/goal_pose`。

### 只有控制板时检查串口频率

不要同时启动整套导航和独立串口桥。确认导航接口对应的串口没有其他占用后，按上面的方式加载
ROS 环境，单独运行 `ros2 run nav_serial_bridge nav_serial_bridge_node`，保持约 30 秒再按 Ctrl+C。
没有 ROS 底盘命令时，桥发送 `vx=vy=0`、小 yaw 请求清零的 16 字节帧；自动模式的下位机只要导航通信在线，零平移时仍固定 `+4 rad/s` 自转。每 5 秒的 `CDC1` 日志给出：

- `tx_ok` 和括号内的 Hz：主机成功写入串口的帧数与平均频率，目标约 50 Hz；
  `tx_failed` 为短写或系统调用失败数，`max_tx_gap` 为相邻成功写入调用的最大间隔。
- `rx_valid` 和 Hz：通过 CRC 的下位机回传帧数与平均频率，当前板子约 500 Hz；
  `rx_crc_bad` 为 CRC 不符的候选帧数，`rx_discarded` 为同步时丢弃的字节数。

这些数字能检查本机定时器、串口写入和回传帧质量。当前固件回传帧没有下行命令的序号或确认计数，
所以 `tx_ok` **不能证明板子收到了每一帧**，`rx_valid` 也无法严格统计板子发出后在上行丢失的帧。
要测真实端到端丢包率，需要在固件接收侧计数，或给下行加序号并在上行回显；改协议时上位机和固件须同时更新。

### 同时检查视觉 CDC0 与导航 CDC1

控制板单独接 USB 时，可手动在两个终端同时运行。先在视觉工程 `/home/mas/桌面/mas_vision`
执行 `cmake --build build --target vision_serial_bench -j4`。导航桥默认查找
`PCCOMM-NAV` 接口；视觉程序的端口配置需另行确认。

终端一从本导航工作区运行：

```bash
source install/setup.bash
ros2 run nav_serial_bridge nav_serial_bridge_node
```

终端二从视觉工程运行：

```bash
cd /home/mas/桌面/mas_vision/build
./vision_serial_bench 30
```

视觉台架入口不启动相机，只在 CDC0 发送零目标角、`fire_advice=0`。导航桥只接收
`/nav_executor/chassis_cmd` 的导航系统指令；没有新指令或指令超过 300 ms 时在 CDC1
发送 `vx/vy/w/mode` 均为零的 16 字节帧。正常指令包含平移速度（m/s）、角速度（rad/s）和底盘模式（uint8），下位机需同步更新协议。不要同时运行视觉 `./base` 或第二个
导航桥。视觉每 3 秒的 `[serial-rate]` 目标为发送约 250 Hz、接收约 500 Hz，
`tx_err`、`crc_errors`、`dropped_bytes`、`queue_dropped` 应为 0；导航每 5 秒的
`CDC1` 目标为发送约 50 Hz、接收约 500 Hz，写入和 CRC 错误应为 0。
这些是主机串口写入与有效回传计数；板端收到多少下行帧仍需固件接收计数或序号回显确认。

## 配置与地图

启动、配置、换图与调参统一见[导航使用说明](docs/usage.md)。地图服务配置为
[params.yaml](mas2027_perception/map_server/config/params.yaml)，其中
`global_map.nav_map_path` 直接选择全局 msgpack；包内地图在
[maps/](mas2027_perception/map_server/maps/)，相对路径按安装后的 `map_server` share 目录解析。
定位 PCD 独立由 [navigation_map.yaml](mas2027_nav_bringup/config/navigation_map.yaml) 选择，
须与导航 msgpack 使用同一场地和坐标系。

源码：搜索与轨迹在 `src/path_planner/`，MPC 与安全监测在 `src/path_executor/`，
第三方数值后端与 qpOASES 在 `vendor/`（均在 `mas2027_nav_executor` 内）。
