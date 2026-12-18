# Unitree Go2 EDU ROS 2 Foxy 单点导航、地图资产热更新与 RTK 融合预留工作空间

面向 **Unitree Go2 EDU（自带 Jetson 拓展坞，Ubuntu 20.04 + ROS 2 Foxy，纯 `eth0` 单网卡 CycloneDDS）** 的机载导航架构。采用“上游驱动底座不动 + 独立扩展包覆盖 + 上位机编排单点执行”的解耦设计：

* **上位机编排 + 单点执行**：移除内置多点循环巡逻，由上位机通过标准 ROS 2 话题（JSON 字符串）逐点下发目标名称至 `nav_task_executor` 执行；遇到行人堵死超时或规划中止时立即取消并上报明确状态与原因，不做盲目重试或跳点。
* **统一地图资产管理与硬禁行区热更新**：`map_assets_manager` 持久化维护点位库（`data/waypoints.json`）与多边形硬禁行区（`data/keepout_zones.json`）。针对 ROS 2 Foxy 无原生 KeepoutFilter 的特点，实时将禁行区栅格化发布到 `/map_nav`（供 `global_costmap`）与 `/keepout/mask`（供 `local_costmap`），同时保持原始 `/map` 干净，不干扰 AMCL 匹配和前端底图展示。
* **统一固定 `map` 坐标系 + 单天线 RTK 融合预留**：默认 `localization_mode:=amcl`（静态底图 `/map` + AMCL，支持固定初始位姿参数或 JSON 话题标定）；预留 `localization_mode:=rtk_ekf`（`rtk_fix_gate` 质量门控 + `robot_localization` 融合全局 `(x, y)`，单天线不注入静态航向，失锁自动平滑退化为里程计）。
* **动态避人与底盘安全兜底**：保留 Foxy `VoxelLayer`（`observation_persistence: 0.0` + `raytrace_range: 5.0`）、去除倒车脱困的行为树 `navigate_w_replanning_no_backup.xml`，以及独立底盘安全过滤层 `/cmd_vel_nav -> cmd_vel_safety_filter -> /cmd_vel`（限速、500 ms 看门狗归零、前向近距硬急停）。

---

## 目录结构

```text
.
├── src/
│   ├── go2_ros2_toolbox/                         # 上机部署时由脚本自动 clone（main 分支）
│   └── go2_patrol_custom/                        # 本项目自定义扩展包
│       ├── config/
│       │   ├── nav2_foxy_go2_params.yaml         # Foxy AMCL + DWB + VoxelLayer + /map_nav & /keepout/mask
│       │   ├── navigate_w_replanning_no_backup.xml # 去除倒车脱困的 Nav2 行为树
│       │   ├── rtk_ekf_foxy.yaml                 # 预留单天线 RTK + EKF 融合参数（robot_localization）
│       │   └── slam_toolbox_foxy.yaml            # slam_toolbox 异步建图参数
│       ├── launch/
│       │   ├── mapping.launch.py                 # 纯建图入口
│       │   └── patrol_nav.launch.py              # 定位(AMCL/RTK) + Nav2 + 安全层 + 地图资产 + 单点执行入口
│       ├── web/
│       │   └── index.html                        # 零外部依赖的单文件离线 Web 监控与交互控制台
│       └── go2_patrol_custom/
│           ├── cmd_vel_safety_filter.py          # 速度限幅 + 看门狗 + 前向点云急停
│           ├── geometry_utils.py                 # 纯 Python/NumPy 多边形校验、点包含与栅格化
│           ├── map_assets_manager.py             # 点位库/禁行区持久化热更新、/map_nav、/keepout/mask、/robot/pose
│           ├── nav_task_executor.py              # 上位机单点任务状态机（NavigateToPose）
│           ├── rtk_fix_gate.py                   # 单天线 RTK 质量门控与 /rtk/status 状态发布
│           └── web_monitor_server.py             # 轻量 Web 后端（零依赖 PNG 编码 + 遥测/控制 HTTP API）
├── scripts/
│   ├── env_foxy_cyclonedds.sh                    # ROS 2 Foxy + unitree_ros2 CycloneDDS 0.10.x（eth0）
│   ├── 0_deploy_deps_on_edu.sh                   # Go2 EDU 拓展坞一键装依赖、编 unitree_ros2 与工作空间
│   ├── 1_start_mapping.sh                        # 后台静默启动建图
│   ├── 2_save_map.sh                             # 保存 maps/<name>.{pgm,yaml} 与 posegraph
│   ├── 3_start_patrol.sh                         # 后台静默启动定位 + Nav2 + 地图资产 + 单点执行栈
│   ├── 4_start_web_monitor.sh                    # 独立按需启停离线 Web 监控与交互控制台
│   └── stop_all.sh                               # 清理后台进程并下发零速停机
├── data/                                         # 实机持久化点位库与禁行区目录（*.json 不入库）
├── maps/                                         # 建图输出目录（上机后自动创建）
└── logs/                                         # 后台日志与 PID 目录（上机后自动创建）
```

---

## ROS 2 JSON 话题接口规范

> **QoS 约定**：状态/快照/栅格话题（`/waypoints/list`、`/keepout/zones`、`/nav/task_status`、`/map_nav`、`/keepout/mask`、`/rtk/status`）均采用 `RELIABLE + TRANSIENT_LOCAL, KEEP_LAST(1)`；指令与回执话题采用 `RELIABLE + VOLATILE, depth=10`。

| 话题 | 消息类型 | 方向 / 发布方 | 说明 |
| :--- | :--- | :--- | :--- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map_server` 发布 | 干净静态底图（供 AMCL 与前端显示） |
| `/map_nav` | `nav_msgs/msg/OccupancyGrid` | `map_assets_manager` 发布 | 底图叠加硬禁行区（`100`），供 `global_costmap` |
| `/keepout/mask` | `nav_msgs/msg/OccupancyGrid` | `map_assets_manager` 发布 | 硬禁行区掩码（区内 `100`、区外 `0`），供 `local_costmap` |
| `/robot/pose` | `std_msgs/msg/String` | `map_assets_manager` 发布 (5 Hz) | `map -> base_link` 位姿 JSON（含 `pose_valid`、`loc_mode`、`rtk_status`） |
| `/localization/set_initial_pose` | `std_msgs/msg/String` | `map_assets_manager` 订阅 | JSON `{"x", "y", "yaw", "frame_id"}` 转发布至 `/initialpose` |
| `/waypoints/cmd` | `std_msgs/msg/String` | `map_assets_manager` 订阅 | 点位增改删查：`upsert` / `delete` / `replace_all` / `clear` / `query` |
| `/waypoints/list` | `std_msgs/msg/String` | `map_assets_manager` 发布 | 当前完整点位库快照（持久化至 `data/waypoints.json`） |
| `/waypoints/ack` | `std_msgs/msg/String` | `map_assets_manager` 发布 | 点位操作回执（`req_id`, `op`, `ok`, `version`, `message`） |
| `/keepout/cmd` | `std_msgs/msg/String` | `map_assets_manager` 订阅 | 禁行区增改删查：`upsert` / `delete` / `replace_all` / `clear` / `query` |
| `/keepout/zones` | `std_msgs/msg/String` | `map_assets_manager` 发布 | 当前完整禁行区多边形列表（持久化至 `data/keepout_zones.json`） |
| `/keepout/ack` | `std_msgs/msg/String` | `map_assets_manager` 发布 | 禁行区操作回执（`req_id`, `op`, `ok`, `version`, `message`） |
| `/nav/task_cmd` | `std_msgs/msg/String` | `nav_task_executor` 订阅 | 单点导航指令：`goto` / `cancel` / `stop` |
| `/nav/task_status` | `std_msgs/msg/String` | `nav_task_executor` 发布 | 任务状态（变更即发 + `RUNNING` 期间 2 Hz 刷新） |
| `/rtk/fix` | `sensor_msgs/msg/NavSatFix` | `rtk_fix_gate` 订阅 | 原始 RTK 定位输入 |
| `/rtk/fix_filtered` | `sensor_msgs/msg/NavSatFix` | `rtk_fix_gate` 发布 | 通过质量门控后的 RTK 固定解输出 |
| `/rtk/status` | `std_msgs/msg/String` | `rtk_fix_gate` 发布 (1 Hz) | RTK 状态（`DISABLED` / `NO_FIX` / `RTK_FLOAT` / `RTK_FIXED`） |

---

## Go2 EDU 拓展坞部署与运行步骤

> **注意**：`src/go2_patrol_custom/resource/go2_patrol_custom` 标记文件会在运行 `scripts/0_deploy_deps_on_edu.sh` 时自动创建；如手动编译，请先执行 `mkdir -p src/go2_patrol_custom/resource && touch src/go2_patrol_custom/resource/go2_patrol_custom`。

### 1. 首次在拓展坞部署依赖与编译

将本仓库同步到 Go2 EDU 拓展坞（例如 `~/go2_patrol_ws`）后执行：

```bash
cd ~/go2_patrol_ws
bash scripts/0_deploy_deps_on_edu.sh
```

脚本会自动完成：
1. 安装 `ros-foxy-navigation2`、`ros-foxy-nav2-bringup`、`ros-foxy-slam-toolbox`、`ros-foxy-robot-localization`、`python3-numpy` 等依赖。
2. 在 `~/unitree_ros2` 源码编译官方 `CycloneDDS 0.10.x` 与 `unitree_ros2`（不依赖 apt 版 `rmw-cyclonedds-cpp`）。
3. 拉取上游 `andy-zhuo-02/go2_ros2_toolbox`（`main` 分支）并执行 `colcon build`。

建议在拓展坞执行一次底层性能与 UDP 缓冲区调优：

```bash
sudo nvpmodel -m 0
sudo sysctl -w net.core.rmem_max=52428800 net.core.rmem_default=26214400
```

### 2. 遥控建图并保存地图

```bash
./scripts/1_start_mapping.sh
# 查看实时日志：tail -f logs/mapping_*.log
```

手持原装遥控器以 **0.2–0.3 m/s** 低速走完场地并回到起点触发回环闭合，然后保存地图：

```bash
./scripts/2_save_map.sh patrol_map
./scripts/stop_all.sh
```

### 3. 启动定位、地图资产管理与单点导航栈（默认 AMCL 模式）

```bash
# 默认模式（等待前端或 RViz2 标定初始位姿）
./scripts/3_start_patrol.sh maps/patrol_map.yaml

# 若每次在固定充电桩/出生点开机，可直接注入初始位姿
./scripts/3_start_patrol.sh maps/patrol_map.yaml \
  set_initial_pose:=true initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0
```

### 4. 点位库、禁行区热更新与单点导航联调命令示例

```bash
# 1) 通过 JSON 标定 AMCL 初始位姿
ros2 topic pub --once /localization/set_initial_pose std_msgs/msg/String \
  '{"data": "{\"x\": 0.0, \"y\": 0.0, \"yaw\": 0.0, \"frame_id\": \"map\"}"}'

# 2) 新增/更新点位 P1（自动持久化至 data/waypoints.json）
ros2 topic pub --once /waypoints/cmd std_msgs/msg/String \
  '{"data": "{\"req_id\": \"r1\", \"op\": \"upsert\", \"waypoint\": {\"name\": \"P1\", \"x\": 1.2, \"y\": 0.5, \"yaw\": 0.0}}"}'

# 3) 热更新多边形硬禁行区（自动落盘 data/keepout_zones.json 并刷新 /map_nav 与 /keepout/mask）
ros2 topic pub --once /keepout/cmd std_msgs/msg/String \
  '{"data": "{\"req_id\": \"k1\", \"op\": \"upsert\", \"zone\": {\"id\": \"z1\", \"name\": \"草坪禁区\", \"points\": [[0.5, 0.5], [1.5, 0.5], [1.5, 1.5], [0.5, 1.5]]}}"}'

# 4) 上位机下发单点任务 / 取消任务 / 急停
ros2 topic pub --once /nav/task_cmd std_msgs/msg/String \
  '{"data": "{\"cmd\": \"goto\", \"task_id\": \"t01\", \"waypoint_name\": \"P1\", \"timeout_sec\": 60.0}"}'

ros2 topic pub --once /nav/task_cmd std_msgs/msg/String \
  '{"data": "{\"cmd\": \"cancel\", \"task_id\": \"t01\"}"}'

ros2 topic pub --once /nav/task_cmd std_msgs/msg/String \
  '{"data": "{\"cmd\": \"stop\"}"}'

# 5) 监控任务状态、机器人位姿与安全过滤状态
ros2 topic echo /nav/task_status
ros2 topic echo /robot/pose
ros2 topic echo /waypoints/ack
ros2 topic echo /keepout/ack
ros2 topic echo /safety_filter/status
```

### 5. 室外单天线 RTK 融合模式切换（预留）

1. 在室外现场测量静态底图 `map` 原点对应的 WGS84 经纬度与航向 `[lat, lon, yaw]`，填入 `src/go2_patrol_custom/config/rtk_ekf_foxy.yaml` 中的 `navsat_transform_node.ros__parameters.datum`。
2. 确保外部 RTK 接收机驱动向 `/rtk/fix`（`sensor_msgs/msg/NavSatFix`）发布定位数据、Go2 底盘正常提供 `/odom` 与 `/imu/data`。
3. 使用 `localization_mode:=rtk_ekf` 启动：

```bash
./scripts/3_start_patrol.sh maps/patrol_map.yaml localization_mode:=rtk_ekf
# 查看 RTK 门控状态（仅 RTK_FIXED 且水平方差达标时转发 /rtk/fix_filtered）
ros2 topic echo /rtk/status
```

### 6. 停止全部进程

```bash
./scripts/stop_all.sh
```

---

## Web 监控与交互控制台

提供零外部依赖、离线内网直连的轻量 Web 控制台（后端 `web_monitor_server`，前端单文件 `web/index.html`），独立按需启停，**不影响正在运行的建图或导航进程**。

### 独立启停命令

```bash
# 后台启动（默认端口 8765，启动后自动打印可访问的 Wi-Fi IP 地址）
./scripts/4_start_web_monitor.sh

# 指定自定义端口启动
./scripts/4_start_web_monitor.sh 9000
# 或 ./scripts/4_start_web_monitor.sh start 9000

# 查看运行状态与访问地址
./scripts/4_start_web_monitor.sh status

# 仅停止 Web 监控服务（不中断建图/导航栈）
./scripts/4_start_web_monitor.sh stop
```

在同局域网 PC / 平板浏览器中打开 `http://<EDU_WIFI_IP>:8765` 即可使用（执行 `./scripts/stop_all.sh` 时也会一并停止 Web 监控）。

### 双模式监控与交互功能

* **建图模式（配合 `1_start_mapping.sh`）**：实时显示增长中的 `/map`（按版本增量以纯 Python/NumPy 编码为 PNG，支持 `940×1373` 以上大地图流畅缩放）、机器狗 `0.76m × 0.40m` 真实脚印与朝向、历史行走轨迹尾迹、已探明自由面积（m²）及红色 `/scan` 点云。
* **导航模式（配合 `3_start_patrol.sh`）**：额外叠加 `/waypoints/list`、`/keepout/zones`、`/plan` 全局路径以及 `/nav/task_status`、`/safety_filter/status`、`/rtk/status` 状态。
* **图上交互能力**：
  * **标定初始位姿**：切换至 `标定初始位姿` 模式，按住确定位置并拖动箭头定朝向，松手发布 `/localization/set_initial_pose`（未运行 `map_assets_manager` 时自动回退直发 `/initialpose`）。
  * **点位管理**：支持图上拖拽 `添加点位` 或侧边栏一键 `以当前位姿存点`，支持删除点位（自动经 `/waypoints/cmd` 落盘 `data/waypoints.json`）。
  * **硬禁行区绘制**：切换至 `绘制禁行区` 模式多点绘制闭合多边形（支持撤销顶点、保存生效、侧边栏悬停高亮、单条删除与二次确认清空），经 `/keepout/cmd` 热更新并持久化。
  * **单点派发与常驻急停**：侧边栏一键 `前往 (Goto)`（可配置超时）与运行中 `取消任务 (Cancel)`；右上角常驻红色 **`急停 STOP`** 按钮，立即下发 `stop` 并向 `/cmd_vel_nav` 发布零速度兜底。

---

## 安全提示

* 实机首次联调务必在空场验证点位保存、禁行区拦截与单点到达后再引入行人测试，全程保持原装遥控器在手随时接管。
* 若 `go2_ros2_toolbox` 实际发布的 2D 激光话题不是 `/scan`，启动时可通过参数覆盖：`./scripts/3_start_patrol.sh maps/patrol_map.yaml scan_topic:=/你的话题名`，并同步修改 `nav2_foxy_go2_params.yaml` 中的 `scan_topic` / `topic`。
