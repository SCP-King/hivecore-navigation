# N01 科研执行交接

**第三轮结果**　[绕行与制动边界](ROUND3_REACHABILITY_RESULTS.md) · 留出集 1200 例，97 例三支均失败。误放行 M0 2.80%、M1 1.87%、同模型 M2 0%、乐观扰动 0.93%。下一步独立标定与整栈复测。

**第二轮结果**　[仿真结果、反例与下一步决策](ROUND2_RESULTS.md) · [实验定义及复现](ROUND2_PROTOCOL.md)
**当前研究入口**　[仿真验证协议](SIMULATION_PROTOCOL.md)。先区分固定路线耗时 H1、最优方向反转 H2 和在线收益 H3。下文保留历史试跑记录，后续试验按新协议预先固定样本量，不按显著性追加样本。

## 分支与安全契约

先执行 `git status -sb`。仅在 research 工作。main（v2.0）与 dev/n01-current（v4.6.34）冻结为 E0，不切换修改、不擅自 push。禁止改动 `config/n01_map_ground_profiles.json`、`config/navigation.yaml`，保持 environment_margin=0.03。仿真只用域 216，禁止接入实机域 55。

## 阶段 1 证据

- **1a**　`scripts/analyze_run_csv_attribution.py` 与 `tests/test_analyze_run_csv_attribution.py` 46/46 PASS。`docs/research/historical_csv_attribution_20261215_16.md` 汇总 26 份 ARRIVED，wheel_align_or_steering 32.44%，obstacle_block_safety 9.19%，localization_feedback 4.44%。归因占比不能直接折算为可节省时间。
- **1b**　`src/scan_planner/plan_manage/include/navigation/lattice_4ws.hpp`、`src/scan_planner/plan_manage/src/navigation_controller.cpp` 遥测默认关闭，历史位级一致性验证及 CTest 6/6 PASS。`scripts/runtime/start_navigation_execution.sh` 支持 N01_RESEARCH_TELEMETRY=1。`scripts/record_research_telemetry.py` 录制，`scripts/calibrate_h1_4ws_steering.py` 校准与配对。`tests/test_calibrate_h1_4ws_steering.py` 本次 5/5，与 1a 合计 51/51 PASS。

### 1c 已完成（仿真端到端验证通过）

2026-12-17 在隔离域 `ROS_DOMAIN_ID=216` 运行 `./scripts/run_sim_h1_pilot.py`，**4/4 ARRIVED，0 碰撞，0 超时**。见[验证报告](sim_h1_pilot_verification.md)和 [JSON](sim_h1_pilot_verification.json)。

| 配对 | same_side（耗时 / 帧数 / wheel_travel） | opposite_side（耗时 / 帧数 / wheel_travel） | Δt（反侧 − 同侧） |
|---|---|---|---|
| p01 | 23.68 s / 1190 / 9.44 rad | 24.08 s / 1208 / 11.26 rad | +0.40 s |
| p02 | 22.56 s / 1132 / 8.29 rad | 23.78 s / 1195 / 12.19 rad | +1.22 s |

- **配对结果**　2/2 为正，平均 Δt = +0.81 s，95% CI [-4.40, +6.02] s。样本少（n=2，df=1），区间宽且跨零。仿真仅验证流程，不能判定实机 H1。
- **双侧决策**　120 个 tick，换侧 4 次，其中可选 4 次（原承诺侧仍可行），必要 0 次。
- **转向**　预对齐减速累计 3.66 s，`|measured_v / v_before_scale|` 时间加权均值 0.834，稳定时间中位数 0.56 s。
- **沙箱外测试**　CTest 6/6 PASS，pytest 64/64 PASS（下方两份归因与标定测试及 `src/n01_sim_harness/test/test_sim_harness_unit.py`）。
- **阶段 2 待修**　`sim_world_node` 发布的 `/joint_states` 速度恒为 0.0，导致报告中 Ω_p90 为 0。将 `plant.steering_rates` 写入 `JointState.velocity`，或在 `scripts/calibrate_h1_4ws_steering.py` 中用有限差分 `|Δq_meas/Δt|` 兜底。若实机底盘也上报零速度，须在实机标定前补上差分兜底。

## 实机 H1 与后续里程碑

1. 经实机授权后在独立实机终端固定甲方定位、同一 PCD、起终点、障碍和限速。用 `N01_RESEARCH_TELEMETRY=1 bash scripts/n01 gui`，每次发目标前运行下列录制命令，到达或终止后 Ctrl+C。取独立空目录，按实际前轮角、PCD、条件和 pair-id 替换参数。随机化对内顺序，收集 3–5 对，保留失败记录。
   ```bash
   python3 scripts/record_research_telemetry.py --out-dir "$OUT" --pair-id p01 --condition same_side --run-tag p01_same --initial-wheel-deg "$DEG" --map-path "$PCD"
   python3 scripts/calibrate_h1_4ws_steering.py --input-dir "$OUT" --md-out "$OUT/h1.md" --json-out "$OUT/h1.json"
   ```
   建议立项门为至少 3 对双 ARRIVED、实测初角与绕行方向吻合、反侧减同侧 95% CI 下界大于零且安全指标无退化。如跨零则报告不确定性，独立设计下一批，反向则复核标签与机理。检查各轮有效激励和死区估计后再建模。
2. **阶段 2**　以实测 Ω_i、t_dead 更新 `src/n01_sim_harness/n01_sim_harness/kinematics_4ws.py`，补最大舵速限幅、起动死区、偏航耦合。模块 A 在上述 lattice_4ws.hpp 依据实测轮角预测剩余通行时间，先用留出轨迹核验 MAE 和排序准确率。模块 B 仅当 G = T_keep − T_switch > Δ_margin 才主动换边，启用时关闭固定 side_hysteresis，保留安全强制换边。
3. **阶段 3**　n01_sim_harness 自动跑 E0 原版、E1 仅 A、E2 仅 B（基线时间估计）、E3 A+B。对称绕障、窄口、S 弯各 10 个共享种子，3×4×10=120 次配对运行。再加临时封路、动态横穿，统一噪声和延迟。外部对比原始 SCAN 适配版、受限 4WS、MPPI。先报全量完成、超时、碰撞、接管及分母，再报共同完成对的时间差和 95% CI、最小净空、换边次数、累计轮角变化、独立真值位置与航向误差。
4. **阶段 4**　实机可控障碍、随机化对内顺序配对复验。冻结算法后单独替换为自研 FAST-LIO2 后端，重复同一协议评估迁移。

## 每次改动后在仓库根目录验证

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=216 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
colcon build --packages-select scan_planner n01_sim_harness
source install/setup.bash
python3 -m pytest -q tests/test_analyze_run_csv_attribution.py tests/test_calibrate_h1_4ws_steering.py src/n01_sim_harness/test
ctest --test-dir build/scan_planner --output-on-failure
git diff --check
```
