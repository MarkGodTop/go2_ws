# Unitree Go2 EDU ROS 2 Foxy 建图、重定位与避人巡逻工作空间

面向 **Unitree Go2 EDU（自带 Jetson 拓展坞，Ubuntu 20.04 + ROS 2 Foxy，内网网卡 `eth0`）** 的机载导航与定点巡逻骨架。采用“上游驱动底座不动 + 独立扩展包覆盖”的解耦结构：

* **建图与纯定位彻底拆分**：建图使用 `slam_toolbox` 异步回环建图；巡逻时仅运行 `map_server + AMCL + Nav2`，避免重复建图变形与 `map -> odom` 跳变。
* **针对 Foxy 的动态避人调优**：`VoxelLayer` 设为 `observation_persistence: 0.0` + `raytrace_range: 5.0` 加快清除行人残影；`DWB` 与自定义行为树移除 `BackUp`（禁盲区倒车），遇到行人优先 `Wait -> ClearCostmap -> 慢速 Spin`。
* **独立底盘安全过滤层**：Nav2 速度统一经 `/cmd_vel_nav -> cmd_vel_safety_filter -> /cmd_vel`，强制限速（`max_vx <= 0.40 m/s`、`min_vx >= 0.0`）、500 ms 无指令归零看门狗、前向扇区近距硬急停（`< 0.45 m` 禁前行，`< 0.30 m` 全停）。
* **逐点巡逻与堵路恢复**：`patrol_manager` 逐点调用 Nav2 `NavigateToPose`，单点被行人堵死时等待 6 s 重试 2 次，仍不可达自动跳过下一站。

---

## 目录结构

```text
.
├── src/
│   ├── go2_ros2_toolbox/                         # 上机部署时由脚本自动 clone（main 分支）
│   └── go2_patrol_custom/                        # 本项目自定义扩展包
│       ├── config/
│       │   ├── nav2_foxy_go2_params.yaml         # Foxy AMCL + DWB + VoxelLayer 避人配置
│       │   ├── navigate_w_replanning_no_backup.xml # 去除倒车脱困的 Nav2 行为树
│       │   ├── slam_toolbox_foxy.yaml            # slam_toolbox 异步建图参数
│       │   └── waypoints.yaml                    # 巡逻航点配置（map 坐标系）
│       ├── launch/
│       │   ├── mapping.launch.py                 # 纯建图入口
│       │   └── patrol_nav.launch.py              # 纯定位 + Nav2 + 安全层 + 巡逻入口
│       └── go2_patrol_custom/
│           ├── cmd_vel_safety_filter.py          # 速度限幅 + 看门狗 + 前向点云急停
│           └── patrol_manager.py                 # 多点循环巡逻状态机
├── scripts/
│   ├── env_foxy_cyclonedds.sh                    # ROS 2 Foxy + unitree_ros2 CycloneDDS 0.10.x（eth0）
│   ├── 0_deploy_deps_on_edu.sh                   # Go2 EDU 拓展坞一键装依赖、编 unitree_ros2 与工作空间
│   ├── 1_start_mapping.sh                        # 后台静默启动建图
│   ├── 2_save_map.sh                             # 保存 maps/<name>.{pgm,yaml} 与 posegraph
│   ├── 3_start_patrol.sh                         # 后台静默启动纯定位 + 避人巡逻
│   └── stop_all.sh                               # 清理后台进程并下发零速停机
├── maps/                                         # 建图输出目录（上机后自动创建）
└── logs/                                         # 后台日志与 PID 目录（上机后自动创建）
```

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
1. 安装 `ros-foxy-navigation2`、`ros-foxy-nav2-bringup`、`ros-foxy-slam-toolbox` 等依赖。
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

手持原装遥控器以 **0.2–0.3 m/s** 低速走完巡逻场地并回到起点触发回环闭合，然后保存地图：

```bash
./scripts/2_save_map.sh patrol_map
./scripts/stop_all.sh
```

### 3. 编辑巡逻航点

将实地测得的 `map` 坐标系坐标写入 `src/go2_patrol_custom/config/waypoints.yaml`（单位：米 / 弧度）。

### 4. 纯定位验证与定点避人巡逻

```bash
./scripts/3_start_patrol.sh maps/patrol_map.yaml
```

默认 `patrol_auto_start:=false`（防止未对齐就起步）：
1. 在 RViz2 / Foxglove 中用 `2D Pose Estimate` 给定初始位姿，确认实时 `/scan` 与地图墙线严密重合。
2. 手握原装遥控器待命，下发启动指令开始巡逻：

```bash
# 启动 / 恢复巡逻
ros2 topic pub --once /patrol/command std_msgs/msg/String "{data: 'start'}"

# 暂停 / 跳过当前点 / 停止并重置
ros2 topic pub --once /patrol/command std_msgs/msg/String "{data: 'pause'}"
ros2 topic pub --once /patrol/command std_msgs/msg/String "{data: 'skip'}"
ros2 topic pub --once /patrol/command std_msgs/msg/String "{data: 'stop'}"

# 查看巡逻与安全过滤状态
ros2 topic echo /patrol/status
ros2 topic echo /safety_filter/status
```

3. 如需全部停止：

```bash
./scripts/stop_all.sh
```

---

## 安全提示

* 实机首次联调务必在空场跑通至少 3 圈再引入行人测试，全程保持原装遥控器在手随时接管。
* 如 `go2_ros2_toolbox` 实际发布的 2D 激光话题不是 `/scan`，启动巡逻时可通过参数覆盖：`./scripts/3_start_patrol.sh maps/patrol_map.yaml scan_topic:=/你的话题名`，并同步修改 `nav2_foxy_go2_params.yaml` 中的 `scan_topic` / `topic`。
