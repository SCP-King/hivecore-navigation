# N01 导航参数与硬编码耦合关系图（SSOT 防漏改手册）

> **目的**：记录本仓库中所有**跨节点、跨配置文件、与硬编码校验/阈值强耦合**的参数，修改任一参数前先对照本表与关系图，避免出现“改了 YAML 触发 `rc=1` 抛异常”或“规划/准入/执行口径不一致导致活锁”的问题。

---

## 一、全局耦合关系总览图

```mermaid
flowchart LR
    subgraph CFG["配置入口 (YAML / Launch / GUI)"]
        YAML["config/navigation.yaml"]
        LAUNCH["live_scan.launch.py"]
        GUI["slam_lite_gui.py"]
    end

    subgraph GEOM["1. 碰撞包络与安全余量链"]
        FP["robot_footprint_node.py<br/>max_steer_rad=±45°"]
        GM["grid_map.cpp<br/>env_margin ∈ [0, 0.2]"]
        PM["planner_manager.cpp<br/>validateLocalPathWithControllerModel"]
        TM_C["trajectory_monitor.py / footprint_collision.py<br/>env_margin ∈ [0, 0.1]"]
        CBF["controller_policies.hpp<br/>PlanarCbfFilter extra_safe_m=0.0"]
        FSE["navigation_controller.cpp<br/>ForwardSafetyEvaluator / clear_for_reverse"]
    end

    subgraph SPD["2. 速度上下限与运动学准入链"]
        CORE["core.py<br/>four_wheel_steer_screen"]
        TM_S["trajectory_monitor.py<br/>admitted_speed_"]
        NC_V["navigation_controller.cpp<br/>vmax / min_moving_speed / min_cruise_v"]
        S4WS["FourWsSmoothFilter<br/>apply_prealign_taper"]
    end

    subgraph ARR["3. 终末进近与到点对齐链"]
        FA["final_approach_radius_m<br/>final_approach_stop_m ≥ 0.015<br/>final_approach_speed_mps ∈ (0, 0.3]"]
        AR["arrival_enter_radius_m ∈ [0.01, 0.15]<br/>arrival_exit_radius_m ∈ (enter, 0.22]"]
        FSM_A["scan_replan_fsm.cpp<br/>final_handoff_radius_ / 0.08m 到达判据"]
    end

    subgraph REC["4. 局部绕行 / 倒车 / 时效看门狗链"]
        DET["scan_replan_fsm.cpp<br/>detour_active_ (0.9m / 1.5m / 8s)"]
        REV["navigation_controller.cpp<br/>reverse_* / anti_lock_resets_"]
        WD["fresh_limit ∈ [0.1, 10.0]<br/>footprint_max_age_s ∈ [0.1, 3.0]"]
    end

    YAML --> GM
    YAML --> TM_C
    YAML --> NC_V
    YAML --> FA
    YAML --> AR
    YAML --> WD
    LAUNCH --> GM
    LAUNCH --> PM
    GUI -->|"cbf_enabled / max_speed_mps"| NC_V

    FP --> GM
    FP --> TM_C
    FP --> FSE
    GM --> PM
    TM_C --> FSE
    CBF -->|"v >= min_cruise_v"| FSE

    CORE --> TM_S
    TM_S --> NC_V
    NC_V --> S4WS
    NC_V --> CBF

    FA --> AR
    AR --> FSM_A
    FSE -->|"has_blocked_hit"| DET
    FSE --> REV
```

---

## 二、五大耦合群与必查校验清单

### 1. 碰撞包络与安全余量链（最易引发“活锁 / 过早避障”）

> **核心不变量**：`grid_map` = `planner_manager` = `trajectory_monitor` = `PlanarCbfFilter` = `ForwardSafetyEvaluator` = `clear_for_reverse` 必须共用同一份 `/n01/robot_footprint` 多边形与同一个 `environment_margin`（当前 `0.03 m`），**严禁任一环节私自叠加大余量**（否则规划放行、执行拒单形成活锁）。

| 参数 / 硬编码 | 当前值 | 所在文件与行号 | 硬编码校验 / 耦合约束 | 改它时必须同步检查 |
| --- | --- | --- | --- | --- |
| `environment_margin` | `0.03` | `config/navigation.yaml` | `grid_map.cpp:80` 校验 `[0, 0.2]`；`footprint_collision.py:18` 与 `trajectory_monitor.py:93` 校验 `[0, 0.1]` | 同步检查 `optimization.dist0` 与 `PlanarCbfConfig::extra_safe_m` |
| `max_steer_rad` | `0.7854` (±45°) | `robot_footprint_node.py:16`、`robot_footprint.py:85` | 默认单测用 `math.pi`，实车节点用 `±45°` 消除假圆盘膨胀 | 改小需确保不超过实车平移最大转向角 |
| `optimization.dist0` | `0.18` | `live_scan.launch.py:468`（**覆盖** `planner.yaml`） | B-spline 软斥力半径；过大（如 `0.33`）会导致几十厘米外提前大绕弯 | 与 `environment_margin` 配套调整 |
| `PlanarCbfConfig::extra_safe_m` | `0.0` | `controller_policies.hpp:1008` | **必须为 `0.0`**；若 >0（如 0.03），在 3~6 cm 窄道会与规划余量冲突造成原地活锁 | 同步检查 `handle_cruise_moving()` 的 CBF 最低速交接 |
| `clear_for_reverse(..., extra)` | `0.0` | `navigation_controller.cpp:1213` | 必须与 `choose_reverse_distance()` 第 420 行 `clear(..., 0.)` 一致 | 若大于决策余量会导致进倒车即被打断 |
| `handle_final_approach` `clear(..., extra)` | `0.0` | `navigation_controller.cpp:1495` | 必须为 `0.0`，否则终点附近易误报 `final_approach_no_safe_direct_command` | 与 `environment_margin` 一致 |

---

### 2. 速度上下限与运动学准入链（最易引发“卡顿 / 龟速爬行”）

> **核心不变量**：`chassis_geometry[6]`（底盘平移最小起动阈值 ≈ `0.010 m/s`） < `final_approach` 收口下限（`0.06 m/s`） ≤ `min_moving_speed_mps`（`0.10 m/s`） ≤ `max_speed_mps`（GUI 设定，默认 `0.40 m/s`）。

| 参数 / 硬编码 | 当前值 | 所在文件与行号 | 硬编码校验 / 耦合约束 | 改它时必须同步检查 |
| --- | --- | --- | --- | --- |
| `max_speed_mps` | `0.4`（GUI 可调） | `config/navigation.yaml:4`、`slam_lite_gui.py:2860` | `navigation_controller.cpp:200` 校验 `[0.01, 1.0]` | 若 GUI 调到 `< min_moving_speed_mps`，控制器已用 `min(vmax_, min_moving_speed_)` 保护 |
| `min_moving_speed_mps` | `0.10` | `config/navigation.yaml:24` | `navigation_controller.cpp:149` 校验 `[0.01, 0.30]` | 同步影响巡航下限 `min_cruise_v`、`evaluate_forward_arc_safety` 降速终止线及 `low_speed_scrub_guard` |
| `final_approach_speed_mps` | `0.14` | `config/navigation.yaml:27` | `navigation_controller.cpp:176` 校验 `(0, 0.30]` | 应 ≥ `min_moving_speed_mps`，避免进入 0.5 m 圈时速度突降 |
| `cbf_enabled` | `true` | `config/navigation.yaml:53`、`slam_lite_gui.py:2875`、`navigation_controller.cpp:130,1795` | GUI `start_navigation_execution(cbf_enabled=False)` 函数签名被 `test_gui_ownership.py` 锁定，**只改调用处默认值，不改函数签名** | 状态上报 JSON 必须绑定 `cbf_enabled_` 变量而非硬编码 `false` |
| `max_yaw_rate_radps` | `0.34` | `config/navigation.yaml:6` | `navigation_controller.cpp:201` 校验 `(0, 0.50]` | `live_scan.launch.py:463` 的 `manager.max_yaw_rate=0.45` 需与底盘转向能力匹配 |

---

### 3. 终末进近与到点对齐链（最易引发 `rc=1` 或“原地拉锯”）

> **核心不变量**：
> `0.015 ≤ final_approach_stop_m ≤ arrival_enter_radius_m < arrival_exit_radius_m < final_approach_radius_m`
> 且 `arrival_exit_radius_m - arrival_enter_radius_m ≥ 0.02 m`（留足原地旋转时的定位微漂滞回，避免进退拉锯）。

| 参数 / 硬编码 | 当前值 | 所在文件与行号 | 硬编码校验 / 耦合约束 | 改它时必须同步检查 |
| --- | --- | --- | --- | --- |
| `final_approach_radius_m` | `0.50` | `config/navigation.yaml:25` | `navigation_controller.cpp:173` 校验 `[0.2, 1.0]` | 需与 `scan_replan_fsm.h:148` 的 `final_handoff_radius_ = 0.50` 保持一致 |
| `final_approach_stop_m` | `0.025` | `config/navigation.yaml:26` | `navigation_controller.cpp:174` 校验 `[0.015, final_approach_radius_)` | 应 ≤ `arrival_enter_radius_m` |
| `arrival_enter_radius_m` | `0.03` | `config/navigation.yaml:28` | `navigation_controller.cpp:127` 校验 `[0.01, 0.15]` | 必须严格 `< arrival_exit_radius_m` |
| `arrival_exit_radius_m` | `0.055` | `config/navigation.yaml:29` | `navigation_controller.cpp:128` 校验 `(arrival_enter_radius_, 0.22]` | 建议至少比 `enter` 大 `0.025 m` 防旋转漂出 |
| `final_yaw_tolerance_rad` | `0.05` | `config/navigation.yaml:7` | `navigation_controller.cpp:115` 校验 `(0, 0.5]` | 配合 `arrival_yaw_hysteresis_rad` 防止朝向抖动 |
| `MEASURED_ARRIVAL` 阈值 | `0.08 m` | `scan_replan_fsm.cpp:790,875` | 规划侧退出目标的距离上限（需同时等待执行器上报 `ARRIVED`） | 必须 `≥ arrival_exit_radius_m` |

---

### 4. 数据新鲜度与看门狗链（最易引发“静默停机 / 启动抛异常”）

| 参数 / 硬编码 | 当前值 | 所在文件与行号 | 硬编码校验 / 耦合约束 | 改它时必须同步检查 |
| --- | --- | --- | --- | --- |
| `feedback.*_max_age_s` / `arrival.confirm_s` | `3.0` / `5.0` / `0.3` | `config/navigation.yaml:9-15` | `navigation_controller.cpp:134` 校验 `[0.1, 10.0]` | 需大于 `GridMap` 单帧最慢耗时（实测 ~0.2 s）与 SLAM 延迟 |
| `watchdog.*_timeout_s` | `4.0 ~ 8.0` | `config/navigation.yaml:28-31` | `navigation_controller.cpp:178-181` 校验 `≥ 0.5` | `replan_timeout_s` 应大于单次局部/全局重规划耗时 |
| `grid_map.footprint_max_age_s` | `3.0` | `config/navigation.yaml:72` | `grid_map.cpp:36` 校验 **`[0.1, 3.0]`**（已贴上限！） | 与 `footprint_client.py` 3 秒预算保持一致 |
| `grid_map.observation_ttl_s` | `3.0` | `config/navigation.yaml:71` | `grid_map.cpp:122` 校验 `[1.0, 30.0]` | 过短会导致盲区障碍过早消失 |
| `low_speed_scrub_guard_s` | `1.0` | `config/navigation.yaml:23` | `navigation_controller.cpp:183` 校验 `[0.2, 5.0]` | 与 `min_moving_speed_mps` 联动触发防磨轮停机 |

---

### 5. 恢复策略与局部绕行链

| 参数 / 硬编码 | 当前值 | 所在文件与行号 | 硬编码校验 / 耦合约束 | 改它时必须同步检查 |
| --- | --- | --- | --- | --- |
| `recovery.reverse_speed_mps` | `0.15` | `config/navigation.yaml:33` | `navigation_controller.cpp:168` 校验 `(0, 0.20]` | 不可超过 `0.20` |
| `recovery.reverse_distance_m` | `0.40` | `config/navigation.yaml:34` | `navigation_controller.cpp:169` 校验 `[0.1, 3.0]` | 需 ≥ 0.15 m 才能通过 `choose_reverse_distance` 有效距离门限 |
| `recovery.reverse_timeout_s` | `10.0` | `config/navigation.yaml:35` | `navigation_controller.cpp:170` 校验 `[0.5, 30.0]` | 需 > `reverse_distance_m / reverse_speed_mps` |
| `recovery.reverse_max_attempts` | `4` | `config/navigation.yaml:36` | `navigation_controller.cpp:171` 校验 `[1, 5]` | 前进超过 `1.5 m` 后自动重置配额与 `anti_lock_resets_` |
| `detour_active_` 退出条件 | `departed ≥ 0.90m` 且前方 `1.50m` 清空，或超时 `8.0s` | `scan_replan_fsm.cpp:1615-1645` | 绕行期间屏蔽 `alignGlobalPrefixToLocal` 和 `checkAndRepairDirtyGlobal` | 退出后设 `force_global_refresh_ = true` 从当前 `odom` 重锚定全局路径 |
| `FourWsLatticeConfig`（4.5B 统一两段 S 弯晶格） | `stage1=0.90m`、`stage2=0.90m`、`max_curvature=1.35`（`R≥0.74m`） | `controller_policies.hpp`、`planner_manager.cpp`、`navigation_controller.cpp` | **规划层与 50 Hz 控制层共用同一套 `FourWsLatticePlanner` + `SceneSnapshot`**；`max_curvature` 必须满足底盘 4WS 转向率限制，否则 `trajectory_monitor` 会降速 | 改 `max_curvature` 时同步核对 `live_scan.launch.py:462`（`min_turn_radius=0.65`） |
| 动态障碍预测避让（4.5C） | 速度筛选 `[0.15, 2.50] m/s`、时效 `≤0.8s`、前瞻自动扩展至 `2.60m` | `dynamic_obstacle_tracker.py` → `/n01/live_navigation/dynamic_obstacle_status` → `navigation_controller.cpp` & `controller_policies.hpp` | 只对真正在移动的障碍（`velocity_valid=true` 且 `0.15..2.5 m/s`）做时间推演与相对速度 CBF，避免把静止物体膨胀成圆；遥测透出 `dynamic_yield` | 勿改动 `/n01/live_navigation/dynamic_obstacle_status` JSON 中 `tracks[].centroid_map / velocity_map_mps / velocity_valid` 字段名 |
| 快流直连 `/cloud` 瞬时层与速度让行（4.6） | 半径 `3.2 m`、快衰减 TTL `0.35 s`、自车过滤 `0.06 m`、地面缓冲 `+0.03 m` | `navigation_controller.cpp`、`controller_policies.hpp`、`grid_map.cpp` | 控制器直接解码 `map` 系 `/cloud` 建瞬时 `fast_scene_`，与 `GridMap` 慢流并存；遥测透出 `fast_cloud` / `speed_yield`；同时 `GridMap::refreshStaticObservations()` 限频 `≥0.40 s` 消除 180 ms 阻塞 | `/cloud` 必须保持 `map` 坐标系；`kSelfMargin=0.06` 需与 `grid_map.live_ego_filter_margin` 对齐 |

---

## 三、改参数后的 30 秒必做冒烟命令

每次修改 `config/navigation.yaml` 或 `navigation_controller.cpp` 后，运行一次即可提前拦截所有构造函数校验 `rc=1`：

```bash
cd /home/demo/lyy/hivecore-navigation
source /opt/ros/humble/setup.bash && source install/setup.bash
timeout -s INT 2 ros2 run scan_planner n01_navigation_controller \
  --ros-args --params-file config/navigation.yaml -p task_id:=smoke_test
```
> 正常输出 `Unified controller: disabled; task=smoke_test; dry_run=false` 且退出码为 `124`（2 秒正常超时）即表示全部参数校验通过。
