# 机器狗文旅巡行系统（罨画池园区）· 狗端（`go2_ws`）接口确认与对接回执

> **对应需求单**：《机器狗文旅巡行系统（罨画池园区）· 暂定事项与待办跟踪》（2026-12-30）
> **回复基准**：当前 `go2_ws`（`go2_patrol_custom` + `go2_ros2_toolbox`）现有代码与既有 ROS 2 接口（未做额外接口变更）
> **运行环境**：Unitree Go2 EDU（Jetson 拓展坞）· Ubuntu 20.04 · ROS 2 Foxy · CycloneDDS 0.10.x（`rmw_cyclonedds_cpp`）
> **回执日期**：2026-12-30

---

## 一、总览回执表（对应原需求单 A / B 两类）

### A. 狗端接入类

| 编号 | 原事项 | 狗端现状 | 回执结论与网关侧动作 |
| :--- | :--- | :--- | :--- |
| **G-01** | `/robot/pose` 字段名与角度单位 | ✅ **已就绪** | 字段为 `frame_id / pose_valid / x / y / yaw / loc_mode / rtk_status / stamp`，`yaw` 单位为**弧度（rad）**，范围 `[-π, π]`；网关按确切字段解析并校验 `pose_valid` |
| **G-02** | `/nav/task_cmd` `patrol_start` schema | ⚠️ **已实现，字段有差异** | 点列表字段名为 **`waypoints`（点位名字符串数组）** 而非 `points`，下发前需先经 `/waypoints/cmd` 同步坐标；`loop` 为布尔值；`dwell_sec` 命名一致（秒） |
| **G-03** | 禁区/电子围栏运行时下发通道（RK-09） | ✅ **已就绪（三重硬兜底）** | 已有独立热更新通道 `/keepout/cmd` + `/keepout/ack` + `/keepout/zones`（自动落盘持久化），**无需**走 `/nav/task_cmd` 或改静态配置 |
| **G-04** | 宇树底层急停接口（`damp` / `standdown`） | ✅ **可直接调用** | 网关可直接发布 `/api/sport/request`（`unitree_api/msg/Request`），`api_id`：`1003`=StopMove、`1005`=StandDown、`1001`=Damp；**必须先发 `/nav/task_cmd` `stop` 断流再发底层急停** |
| **G-05** | TTS 实现与音频硬件 | ⏸ **狗端尚未实现** | 认同 Jetson 外接音箱方案；**请平台侧提供 `/tts/cmd` 与 `/tts/status` 确切 JSON Schema** 后排期开发 |
| **G-06** | 狗端网络信号 / 时延评估 | ⚠️ **`LowState` 不含该字段** | 宇树 `LowState` 无 Wi-Fi/4G RSSI 与时延，需在机载 Jetson 系统层与 MQTT 心跳实采；另请网关改订低频 `/lf/lowstate`（`BEST_EFFORT`） |

### B. 底图类

| 编号 | 原事项 | 狗端现状 | 回执结论与需确认事项 |
| :--- | :--- | :--- | :--- |
| **M-01** | 真实底图接入（PGM + yaml） | ⚠️ **测试图已就绪 / 架构需确认** | 仓库已有 `maps/patrol_map.{pgm,yaml}`（`940×1373`，`0.05 m/px`）可先行联调；**但室外大园区 `outdoor_rolling` 模式不运行 `map_server`、不发布 `/map`**，请确认正式部署模式 |
| **M-02** | 罨画池园区正式平面图（Q-17） | ⏸ 依赖园区方 | 若采用室外 RTK 滚动窗口模式，此项将作为**主底图来源**（经 `mapService.saveBasemap` + 地理配准导入），不再是可选项 |
| **M-03** | 文保禁区正式范围数据（Q-17） | ⏸ 依赖园区方/文物部门 | 数据到位后需按统一坐标基准转换为 `map` 坐标系米制多边形，经 `/keepout/cmd`（`replace_all`）下发狗端即可生效并落盘 |
| **M-04** | 示意图替换确认 | ⏸ 待 M-01 / M-02 到位 | 联调阶段可先用现成 `patrol_map` 验证端到端底图下发链路 |

---

## 二、A 类逐项接口规范详述

### G-01：`/robot/pose` 位姿话题（可直接定稿）

* **话题名**：`/robot/pose`
* **消息类型**：`std_msgs/msg/String`（UTF-8 JSON 字符串）
* **发布节点 / 频率**：`map_assets_manager`，默认 `5 Hz`
* **QoS**：`RELIABLE + VOLATILE + KEEP_LAST(10)`

**JSON 示例**：

```json
{
  "frame_id": "map",
  "pose_valid": true,
  "x": 1.2345,
  "y": -0.5678,
  "yaw": 1.5708,
  "loc_mode": "voxel",
  "rtk_status": "DISABLED",
  "stamp": 1735530000.123
}
```

**字段说明**：

| 字段 | 类型 | 单位 / 范围 | 说明 |
| :--- | :--- | :--- | :--- |
| `frame_id` | `string` | 固定 `"map"` | 坐标系名称 |
| `pose_valid` | `boolean` | `true / false` | TF `map -> base_link` 是否有效；为 `false` 时 `x/y/yaw` 为 `0.0`，**网关须忽略无效帧** |
| `x` | `number` | 米（`m`），保留 4 位小数 | `map` 坐标系 X |
| `y` | `number` | 米（`m`），保留 4 位小数 | `map` 坐标系 Y |
| `yaw` | `number` | **弧度（`rad`）**，`[-π, π]`，保留 4 位小数 | 平面偏航角，由四元数 `atan2` 解算，逆时针为正（若前端需角度，请网关自行 `math.degrees(yaw)` 转换） |
| `loc_mode` | `string` | `"voxel" \| "amcl" \| "rtk_ekf" \| "lio_rtk"` | 当前启动的定位模式 |
| `rtk_status` | `string` | `"DISABLED" \| "NO_FIX" \| "RTK_FLOAT" \| "RTK_FIXED" \| "DATUM_MISMATCH"` | RTK 门控状态 |
| `stamp` | `number` | Unix 秒级时间戳（保留 3 位小数） | 机载系统墙钟时间 |

> **关联可选话题**（按需接入）：
> * **定位健康度**：`/localization/status`（`std_msgs/msg/String`，`RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)`），含 `health`（`"GOOD" / "COASTING" / "WEAK" / "LOST" / "UNLOCALIZED"`）、`score`、`stamp` 等字段。
> * **RTK 详细状态**：`/rtk/status`（`std_msgs/msg/String`，`RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)`，1 Hz），含 `enabled`、`mode`、`gga_quality`、`num_sats`、`hdop`、`cov_x`、`cov_y`、`datum_dist_m`、`age_sec`、`fixed_age_sec`。
> * **远程标定初始位姿**：向 `/localization/set_initial_pose`（`std_msgs/msg/String`，`RELIABLE + VOLATILE`）发布 `{"x": 0.0, "y": 0.0, "yaw": 0.0, "frame_id": "map"}`（`yaw` 同样为**弧度**），`map_assets_manager` 会自动转发布为 `/initialpose`。

---

### G-02：`/nav/task_cmd` 与 `/nav/task_status`（请网关按现有协议适配）

#### 1. `patrol_start` 确切 Schema

* **话题名**：`/nav/task_cmd`
* **消息类型**：`std_msgs/msg/String`
* **QoS**：`RELIABLE + VOLATILE + KEEP_LAST(10)`

```json
{
  "cmd": "patrol_start",
  "task_id": "patrol_20261230_01",
  "waypoints": ["P1", "P2", "P3"],
  "loop": true,
  "dwell_sec": 2.0,
  "timeout_sec": 90.0
}
```

**字段语义与关键差异说明**：

| 字段 | 必填 | 类型 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `cmd` | 是 | `string` | — | 固定 `"patrol_start"` |
| `waypoints` | 否 | `string[]` | 全部已注册点位顺序 | **注意：字段名是 `waypoints` 而非 `points`，元素是已注册的点位名称字符串，不是坐标数组。** 留空或不传时默认按 `/waypoints/list` 全部点位依次巡航 |
| `loop` | 否 | `boolean` | `false` | `false`：单圈走完最后一点后结束并上报 `SUCCEEDED / PATROL_COMPLETED`；`true`：无限循环（`patrol_lap` 递增），直到收到 `cancel` / `stop` 或连续失败达到上限（默认 `2` 次） |
| `dwell_sec` | 否 | `number` | `2.0` | 每到达一个点位后的停留秒数，范围夹紧 `[0.0, 300.0]`；`> 0.05` 时上报 `state="RUNNING", reason="PATROL_DWELL"` 并倒计时 `dwell_remaining_sec` |
| `task_id` | 否 | `string` | `patrol_<ms>` | 任务 ID，缺省由狗端自动生成；每段子任务回传的 `task_id` 格式为 `<patrol_id>_L<lap>_<index>` |
| `timeout_sec` | 否 | `number` | `90.0` | 单段导航超时秒数（须 `> 0`） |

#### 2. 路线下发前置步骤：点位库同步（`/waypoints/cmd`）

由于 `patrol_start` 通过**点位名称**引用坐标，网关 `_do_route_deploy` 在发布 `patrol_start` 之前，**必须先同步点位库**（否则 `nav_task_executor` 会预检失败并返回 `WAYPOINT_NOT_FOUND`）：

* **下发话题**：`/waypoints/cmd`（`std_msgs/msg/String`，`RELIABLE + VOLATILE + depth=10`）
* **推荐同步方式**（全量覆盖 `replace_all`，亦可单点 `upsert` / `delete` / `clear` / `query`）：

```json
{
  "req_id": "wp_sync_001",
  "op": "replace_all",
  "waypoints": [
    { "name": "P1", "x": 1.2, "y": 0.5, "yaw": 0.0 },
    { "name": "P2", "x": 4.8, "y": 1.0, "yaw": 1.5708 }
  ]
}
```

* **同步回执话题**：`/waypoints/ack`（`RELIABLE + VOLATILE`）→ `{"req_id": "wp_sync_001", "op": "replace_all", "ok": true, "version": 3, "message": "replaced"}`
* **点位快照话题**：`/waypoints/list`（`RELIABLE + TRANSIENT_LOCAL`）→ 持久化保存于 `data/waypoints.json`
* **建议时序**：发布 `/waypoints/cmd` → 等待 `/waypoints/ack` 返回 `ok: true`（或确认 `/waypoints/list` 版本更新）→ 再发布 `/nav/task_cmd` `patrol_start`。

#### 3. 其他已支持的 `/nav/task_cmd` 指令

```json
// 单点导航（按已注册点位名）
{"cmd": "goto", "task_id": "t01", "waypoint_name": "P1", "timeout_sec": 90.0}

// 任意坐标点导航（无需预先注册点位库，yaw 单位弧度）
{"cmd": "goto_pose", "task_id": "t02", "x": 2.5, "y": -1.0, "yaw": 0.0, "label": "临时点", "frame_id": "map", "timeout_sec": 90.0}

// 拓扑路网导航（用于室外长距离多段路径，依赖 /topo/graph）
{"cmd": "goto_node", "task_id": "t03", "node_id": "R005"}

// 取消当前任务或巡航（不传 task_id 亦可取消任意运行中任务/巡航）
{"cmd": "cancel", "task_id": "t01"}

// 急停（取消任务/巡航并向 /cmd_vel_nav 下发零速）
{"cmd": "stop"}
```

> **室外大园区提示**：在 `outdoor_rolling`（滚动窗口 `36m × 36m`、单段上限 `14m`）模式下，`goto` / `goto_pose` / `goto_node` 已内置长距离自动分段/拓扑路由；但现有 `patrol_start` 的每段直接下发 Nav2 目标，未做自动分段。若在室外大园区使用 `patrol_start`，请确保相邻巡航点间距 `≤ 14 m`，或由平台/网关按点逐段下发 `goto` / `goto_pose` / `goto_node`。

#### 4. 任务状态回传：`/nav/task_status`

* **话题 / QoS**：`/nav/task_status`，`std_msgs/msg/String`，`RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)`（状态变更即发，运行/停留期间 `2 Hz` 刷新）

```json
{
  "task_id": "patrol_01_L1_2",
  "waypoint_name": "P2",
  "state": "RUNNING",
  "reason": "OK",
  "distance_remaining": 3.452,
  "elapsed_sec": 12.4,
  "patrol_active": true,
  "patrol_loop": true,
  "patrol_index": 2,
  "patrol_total": 5,
  "patrol_lap": 1,
  "route_active": false,
  "route_leg_index": 0,
  "route_leg_total": 0,
  "route_target": "",
  "dwell_remaining_sec": 0.0,
  "stamp": 1735530012.456
}
```

* **`state` 枚举**：`IDLE` | `RUNNING` | `SUCCEEDED` | `FAILED` | `CANCELED`
* **常见 `reason` 枚举**：
  * 正常 / 巡航过程：`OK`、`PATROL_DWELL`、`PATROL_COMPLETED`、`PATROL_SKIP_SETTLE`、`ROUTE_COMPLETED`
  * 禁区与定位拦截：`GOAL_IN_KEEPOUT`、`GOAL_TOO_CLOSE_KEEPOUT`、`LOCALIZATION_LOST`
  * 参数与执行异常：`WAYPOINT_NOT_FOUND`、`EMPTY_ROUTE`、`INVALID_POSE`、`NO_ROBOT_POSE`、`TOPO_NODE_NOT_FOUND`、`NAV2_UNAVAILABLE`、`GOAL_REJECTED`、`ACCEPT_TIMEOUT`、`BLOCKED_TIMEOUT`、`NAV2_ABORTED`
  * 取消：`CANCELED_BY_CMD`、`PREEMPTED`

---

### G-03：禁区 / 电子围栏运行时下发通道（已就绪，满足 RK-09 兜底）

狗端已完整实现独立运行时热更新通道，**无需改动 launch 参数、无需走 `/nav/task_cmd`、无需重启导航栈**。

* **下发话题**：`/keepout/cmd`（`std_msgs/msg/String`，`RELIABLE + VOLATILE + KEEP_LAST(10)`）
* **回执话题**：`/keepout/ack`（`std_msgs/msg/String`，`RELIABLE + VOLATILE + KEEP_LAST(10)`）
* **快照话题**：`/keepout/zones`（`std_msgs/msg/String`，`RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)`）
* **持久化文件**：`data/keepout_zones.json`（原子写入，狗端重启后自动加载生效）

**支持的操作 `op`**：

```json
// 1) 全量同步覆盖（推荐平台下发文保禁区时使用）
{
  "req_id": "gf_sync_001",
  "op": "replace_all",
  "zones": [
    {
      "id": "wenmiao_core",
      "name": "文庙本体禁区",
      "points": [[10.0, 5.0], [22.0, 5.0], [22.0, 18.0], [10.0, 18.0]]
    },
    {
      "id": "luyouci_core",
      "name": "陆游祠禁区",
      "points": [[-8.0, 12.0], [-2.0, 12.0], [-2.0, 20.0], [-8.0, 20.0]]
    }
  ]
}

// 2) 单条新增或更新
{"req_id": "gf_002", "op": "upsert", "zone": {"id": "z1", "name": "尊经阁禁区", "points": [[0.5, 0.5], [1.5, 0.5], [1.5, 1.5], [0.5, 1.5]]}}

// 3) 单条删除 / 清空 / 查询
{"req_id": "gf_003", "op": "delete", "id": "z1"}
{"req_id": "gf_004", "op": "clear"}
{"req_id": "gf_005", "op": "query"}
```

* **校验规则**：`id` 为非空字符串；`points` 至少包含 3 个 `[x, y]` 有限数值顶点（`map` 坐标系，单位米，闭合边自动首尾相连）。
* **回执示例（`/keepout/ack`）**：
  ```json
  {"req_id": "gf_sync_001", "op": "replace_all", "ok": true, "version": 4, "message": "applied"}
  ```
* **狗端已生效的三重文保红线硬兜底**：
  1. **任务预检拦截（`nav_task_executor`）**：目标位于禁区内或距边界 ≤ 安全裕度（室内 `0.32 m` / 室外 `0.50 m`）直接拒单；若运行中热更新禁区覆盖了当前目标，自动中止任务。
  2. **代价地图热更新（`map_assets_manager`）**：即时栅格化叠加至 `/map_nav`（全局代价地图）与 `/keepout/mask`（局部代价地图），室外滚动窗口模式下同时以 `2 Hz` 向 `/keepout/cloud`（`base_link` 坐标系点云）注入禁区障碍，并异步清空全局/局部代价地图缓存。
  3. **20 Hz 底盘速度硬刹（`cmd_vel_safety_filter`）**：实时结合 `/robot/pose` 做 `0.50 s` 前瞻预测；距禁区 ≤ `0.90 m`（定位降级时扩至 `2.50 m`）限速至 `0.25 m/s`，≤ `0.45 m` 硬拦截趋近/切向移动（仅允许原地转向或明确远离撤离），进入禁区直接硬停；室外模式下启用 `geofence_fail_closed: true`（存在禁区且位姿超时即停车）。实时拦截状态可在 `/safety_filter/status`（`std_msgs/msg/String`）监控。

---

### G-04：宇树低层急停接口（`damp` / `standdown`）

* **可否调用**：**可以。** 工作空间已安装 `unitree_api` 消息包，宇树底层驱动已原生监听 ROS 2 话题 `/api/sport/request`，Python 网关无需链接 C++ SDK，直接发布标准 ROS 2 消息即可。
* **话题 / 消息类型**：`/api/sport/request`，`unitree_api/msg/Request`
* **常用 `api_id` 对照**（来源：`ros2_sport_client.h`）：

| 指令 | `api_id` | 动作说明 | 急停使用建议 |
| :--- | :--- | :--- | :--- |
| `StopMove` | `1003` | 立即刹停当前移动，保持站立 | 常规软急停首选 |
| `StandDown` | `1005` | 停止并原地趴下 | **推荐作为远程高级急停**（安全可控） |
| `Damp` | `1001` | 阻尼模式，全关节泄力软倒 | **仅极端紧急情况使用**：石板硬地直接泄力可能砸伤机身，且需发 `1006` / `1004` 才能重新站起 |
| `BalanceStand` | `1002` | 平衡站立 | 恢复用 |
| `StandUp` | `1004` | 站起（锁关节） | 从 `StandDown` 恢复用 |
| `RecoveryStand` | `1006` | 异常/阻尼倒地恢复站立 | 从 `Damp` 恢复用 |

**Python 网关最小调用示例**：

```python
from unitree_api.msg import Request

req = Request()
req.header.identity.api_id = 1005  # 1003=StopMove, 1005=StandDown, 1001=Damp
req.parameter = ""
self.sport_pub.publish(req)
```

> **关键安全时序（必须遵守）**：
> `go2_base` 节点收到任何 `/cmd_vel` 都会向 `/api/sport/request` 转发 `Move` / `StopMove`。因此网关 `_do_estop` **必须按如下顺序执行**：
> 1. 先向 `/nav/task_cmd` 发送 `{"cmd": "stop"}`（取消 Nav2 任务并向 `/cmd_vel_nav` 下发零速）；
> 2. 间隔约 `100 ~ 200 ms` 待速度流停止后，再向 `/api/sport/request` 发送 `StandDown (1005)` 或 `Damp (1001)`；
> 3. **切勿在 Nav2 仍在持续发 `/cmd_vel` 时直接发 `StandDown`/`Damp`**，否则会被后续 `Move` 帧干扰。

---

### G-05：TTS 语音播报节点与硬件

* **狗端现状**：当前 `go2_ws` 尚未实现 TTS 播报节点（仓库内仅存在 `unitree_go/msg/AudioData.msg` 消息定义，无业务播报代码）。
* **硬件建议**：赞同需求单建议，采用 **Jetson Orin Nano 外接 USB / 3.5mm 功放音箱**（不依赖宇树闭源语音通道，延迟低、音量与离线部署可控）。
* **待平台侧确认后排期**：既然平台/网关代码已按 `/tts/cmd` + `/tts/status` 形态对齐，请提供以下精确规格，狗端即可据此开发节点实现零改动对接：
  1. `/tts/cmd` 与 `/tts/status` 的消息类型（是否为 `std_msgs/msg/String` JSON）及完整字段定义（如 `req_id / text / audio_id / volume / interrupt / priority / state / error` 等）；
  2. QoS 要求；
  3. 需求范围：是否只需本地离线 TTS 文本合成（如 `piper` / `sherpa-onnx`），还是同时需要播放预录 WAV/MP3 讲解音频与打断队列管理。

---

### G-06：网络信号 / 时延评估与底层遥测接入指引

* **现状说明**：`unitree_go/msg/LowState` 仅包含机器人底层电控数据（BMS 电池、电机温度/状态、IMU、足端力、遥控器键值等），**不含 Wi-Fi / 4G 信号强度或网络时延字段**（其中 `bandwidth` 为底盘内部总线带宽，非无线信号）。
* **真实采集方案建议（网关所在机载 Jetson 系统层采集）**：
  * **Wi-Fi 信号（`network` 0~4 格）**：读取 `/proc/net/wireless` 或执行 `iw dev wlan0 link` 获取 RSSI（dBm）并分段映射为 0~4 格；
  * **4G 信号（若室外使用 4G 模组）**：通过 `mmcli`（ModemManager）或串口 `AT+CSQ` 读取信号质量；
  * **网络时延（`latencyMs`）**：由网关定期统计到云端/后端 MQTT Broker 的心跳包 RTT（或 TCP/ICMP RTT）。
* **底层状态订阅提醒（避免网关 CPU 过载）**：
  * 建议网关订阅低频状态话题 **`/lf/lowstate`**（`unitree_go/msg/LowState`）与 **`/lf/sportmodestate`**（`unitree_go/msg/SportModeState`），**不要订阅 500 Hz 的 `/lowstate`**；
  * **QoS 必须配置为**：`BEST_EFFORT + VOLATILE + KEEP_LAST(1)`（否则在 CycloneDDS 下可能收不到数据）；
  * 狗端已实测可用的关键字段：
    * `/lf/lowstate`：`bms_state.soc`（电量 %）、`bms_state.status`（`8`=正常放电，`11`=告警）、`power_v`（电压 V）、`imu_state.temperature`（IMU 温度 °C）、`motor_state[0..11].temperature`（12 关节电机温度 °C）；
    * `/lf/sportmodestate`：`mode`、`gait_type`、`body_height`（机身高度 m）、`error_code`（状态 ID：`100`=灵动，`1001`=阻尼，`1002`=站立锁定）。

---

## 三、B 类底图与坐标系对接回复（M-01 ~ M-04）

### 1. 现成测试底图（可立即用于联调）

* 仓库内已有实机建图产物：`maps/patrol_map.pgm` + `maps/patrol_map.yaml`（尺寸 `940 × 1373 px`，分辨率 `0.05 m/px`，约 `47.0 m × 68.65 m`，`origin: [-31.3, -68.7, 0]`）。
* **联调注意事项**：
  * `maps/patrol_map.yaml` 第 1 行当前为机载绝对路径 `image: /home/unitree/go2_ws/maps/patrol_map.pgm`，拷贝到平台后端使用 `mapService.saveBasemap` 时需改为相对路径 `image: patrol_map.pgm`；
  * 静态地图模式下，网关订阅 `/map`（`nav_msgs/msg/OccupancyGrid`）时，**QoS 必须设为 `RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)`**，否则无法收到 `map_server` 发布的 latched 底图。

### 2. 核心架构分歧确认（⚠️ 请平台 / 前端重点确认）

当前 `go2_ws` 支持两种导航运行模式，对底图来源有本质区别：

| 运行模式 | 启动方式 | 是否发布 `/map` | 适用场景 | 前端底图接入方式 |
| :--- | :--- | :--- | :--- | :--- |
| **室内/局部静态图模式**<br>（`indoor_static` + `voxel` / `amcl`） | `./scripts/3_start_patrol.sh maps/<name>.yaml` | ✅ `map_server` 持续发布 latched `/map` | 中小尺度封闭/半封闭区域 | 符合需求单 M-01：网关监听 `/map` 自动转 PNG + calibration，或手动导入 PGM + yaml |
| **室外大园区滚动窗口模式**<br>（`outdoor_rolling` + `rtk_ekf` / `lio_rtk`） | `./scripts/3_start_patrol.sh outdoor rtk_ekf ...` | ❌ **无静态图（map-free），不启动 `map_server`，不发布 `/map`** | **罨画池 281m × 214m 室外全园** | **需走 M-02**：采用园区平面图 / 正射高清图，通过 `mapService.saveBasemap` 导入，并与狗端 RTK `datum (lat, lon, yaw)` 做地理坐标配准 |

### 3. M-02 / M-03 坐标统一约定

* 狗端所有导航与安全接口（`/robot/pose`、`/waypoints/cmd`、`/keepout/cmd`）均统一在 **`map` 局部平面直角坐标系（单位：米，右手系）** 下工作。
* 若园区方提供的是 WGS84 经纬度 / GeoJSON / CAD 平面图与文保禁区（文庙、陆游祠、尊经阁本体等）：
  * 在 `outdoor_rolling + rtk_ekf` 模式下，狗端 `map` 原点 `(0, 0)` 锚定在配置参数 `[rtk_datum_lat, rtk_datum_lon, rtk_datum_yaw]`（ENU 局部切平面）；
  * 需由双方提前锁定同一组 `datum` 基准点，平台/网关侧将 GeoJSON/CAD 坐标换算为 `map` 坐标系米制多边形后，再通过 `/keepout/cmd`（`replace_all`）同步给狗端。

---

## 四、附录：ROS 2 话题与 QoS 速查及部署环境要求

### 1. 话题与 QoS 速查表

| 话题 | 消息类型 | 方向（相对狗端） | QoS（Reliability / Durability / Depth） |
| :--- | :--- | :--- | :--- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 狗端发布（仅静态图/建图模式） | `RELIABLE` / `TRANSIENT_LOCAL` / `1` |
| `/robot/pose` | `std_msgs/msg/String` | 狗端发布（5 Hz） | `RELIABLE` / `VOLATILE` / `10` |
| `/localization/status` | `std_msgs/msg/String` | 狗端发布（1~2 Hz） | `RELIABLE` / `TRANSIENT_LOCAL` / `1` |
| `/localization/set_initial_pose` | `std_msgs/msg/String` | 狗端订阅 | `RELIABLE` / `VOLATILE` / `10` |
| `/rtk/status` | `std_msgs/msg/String` | 狗端发布（1 Hz） | `RELIABLE` / `TRANSIENT_LOCAL` / `1` |
| `/waypoints/cmd` | `std_msgs/msg/String` | 狗端订阅 | `RELIABLE` / `VOLATILE` / `10` |
| `/waypoints/list` | `std_msgs/msg/String` | 狗端发布（快照） | `RELIABLE` / `TRANSIENT_LOCAL` / `1` |
| `/waypoints/ack` | `std_msgs/msg/String` | 狗端发布 | `RELIABLE` / `VOLATILE` / `10` |
| `/keepout/cmd` | `std_msgs/msg/String` | 狗端订阅 | `RELIABLE` / `VOLATILE` / `10` |
| `/keepout/zones` | `std_msgs/msg/String` | 狗端发布（快照） | `RELIABLE` / `TRANSIENT_LOCAL` / `1` |
| `/keepout/ack` | `std_msgs/msg/String` | 狗端发布 | `RELIABLE` / `VOLATILE` / `10` |
| `/nav/task_cmd` | `std_msgs/msg/String` | 狗端订阅 | `RELIABLE` / `VOLATILE` / `10` |
| `/nav/task_status` | `std_msgs/msg/String` | 狗端发布（事件 + 2 Hz） | `RELIABLE` / `TRANSIENT_LOCAL` / `1` |
| `/safety_filter/status` | `std_msgs/msg/String` | 狗端发布（变更触发） | `RELIABLE` / `VOLATILE` / `10` |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | 狗端安全过滤层订阅 | `RELIABLE` / `VOLATILE` / `10` |
| `/api/sport/request` | `unitree_api/msg/Request` | 宇树底层订阅 | `RELIABLE` / `VOLATILE` / `10` |
| `/lf/lowstate` | `unitree_go/msg/LowState` | 宇树底层发布 | `BEST_EFFORT` / `VOLATILE` / `1` |
| `/lf/sportmodestate` | `unitree_go/msg/SportModeState` | 宇树底层发布 | `BEST_EFFORT` / `VOLATILE` / `1` |

### 2. 网关部署环境要求

* 若 `gateway/ros_gateway.py` 部署在 Go2 EDU 机载 Jetson 上，启动进程前**必须先加载环境脚本**：
  ```bash
  source /home/unitree/go2_ws/scripts/env_foxy_cyclonedds.sh
  ```
  以确保使用与 `unitree_ros2` 一致的 **CycloneDDS 0.10.x（`rmw_cyclonedds_cpp`）**、`ROS_DOMAIN_ID=0` 与 `eth0` 网卡绑定，否则可能无法发现 `/lf/lowstate` 或出现 DDS 通信失败。
* 若网关部署在外部主机经局域网跨机通信，需同步配置 CycloneDDS Peer 列表（参考仓库根目录 `cyclonedds_wifi_rviz.xml`）。

---

## 五、待前端 / 平台侧确认反馈事项

1. **G-02 路线下发方式**：确认网关 `_do_route_deploy` 是否按现有协议改为「先 `/waypoints/cmd`（`replace_all`）同步坐标 → 再发 `/nav/task_cmd` `patrol_start`（传 `waypoints` 名称数组）」。
2. **G-05 TTS 协议**：请提供 `/tts/cmd` 与 `/tts/status` 的确切 JSON Schema 及播报能力需求，以便狗端排期实现节点。
3. **M-01 / M-02 底图模式**：请确认罨画池演示/上线阶段是采用**局部静态 PGM 建图（有 `/map`）**，还是**全园室外 RTK 滚动窗口（无 `/map`，使用园区平面图 + `datum` 配准）**。
4. **G-04 急停策略**：请确认平台「急停」按钮默认触发 `StopMove (1003)` 还是 `StandDown (1005)`，以及是否单独提供「紧急泄力 `Damp (1001)`」二次确认入口。
