# 第二轮 · 移动中换路的配对仿真

在评估结果前固定实验定义。第一批为 E0 原控制器的隔离 ROS 录制。第二批为运动状态配对诊断。两批不能合并。正式的 A/B 方法尚未选定，不能把强制保持或切换当成 E1–E3。

1. E0 采用域 216、本机通信、0.4 m/s、0.34 rad/s、原运行参数、仿真定位、带符号 FK。场景取自 run_research_stack.py。每次 38 s 目标时限，保留失败及重跑。分别核对 controller ARRIVED、仿真位置误差 ≤0.10 m、航向误差 ≤5°、碰撞与越界。报告 A* 和到首条可执行轨迹的不同统计口径。ROS 默认点导航不要求终点航向。模拟器不连接实机。
2. 运动前缀持续 1 s，左弧、右弧或直行，从直轮起步，进入统一车体局部坐标系。该坐标系在分叉时置零，相当于让镜像入口抵达相同决策位姿；保存未变换的前缀。克隆完整轮角、舵速、命令队列和初始速度，左右各独立运行。使用相同几何、相同定位扰动时序。转向预对齐开关仅作机理诊断，按现有减速曲线近似，不能用于实机。
3. 对称、窄口、连续 S 三类各 10 个配对种子，每个种子在同一侧切入，交叉 2 路 × 2 预对齐设置，共 120 次。种子改变小幅速度、响应与测量扰动。另测镜像、障碍偏移、响应速度、车速、指令时延、重复强制换边、封路及行人。首轮静止组也重新记录逐帧。所有条件保留失败。动态场景对比按分叉后时间或按位置启动，触发不同不构成配对因果证据。
4. 使用相同 0.03 m 净空、固定保守车体矩形、共同出口、0.10 m 与 5°，时间差在 ±40 ms 视为平局。路径误差超限、净空不足均单独统计。H1 比较同一侧路线从不同前缀出发，H2 比较同一初态下左右通过时间排序。分别记录方向选择与成本变化。接触或净空失败后不再计时。连续换边为人为施加的干预，不能代表现有控制器的实际振荡率。
5. 分析以描述性配对差异为主，不把时序帧当独立样本。对三组 10 种子采用按种子配对重采样的均值区间，仅衡量本场景下扰动敏感性。该轮不拟合算法，不依结果追加同分布样本。

## 追加探索与复现

以下项目在看到首批数据后确定，单列为探索。每个编号均保留成功和失败。预热时间是实验变量，未添加到生产系统。采用实际 ROS 时钟，DDS 到达顺序、CPU 调度与录包负载无法保证复现到同一帧。

- 轨迹干预组取 20 ms，额外一组 10 ms。左右各约 1 m 幅值，经过 6 m 后回中，再行 1.5 m。S 弯增加第二个反向 6 m 波段。固定矩形由存档轮廓各轴最大绝对值生成。按步采样，触及 3 cm 以内立即截尾。退出时有横向与朝向要求，中间跟踪误差保留峰值，没有另设横向停车阈值。
- 462 次包括 120 次配对、镜像、初态和理想响应对照、速度、噪声、偏置、延迟及强制换侧。分叉后每 0.3 秒强制换边，共 0、1、2、4 次。追加独立的 288 次交叉扫描，障碍偏移 ±5、±10 cm，指令队列 0、100、300 ms，舵速 0.8、1.57 rad/s。每格左右和直行三种入口各两路，再切换近似减速。此处指令延迟与 SLAM 的位姿年龄分开。近似曲线以 0.18、0.27 rad 和 0.1 m/s 为参数，没有复制生产控制器全套状态和保护。
- 每个 npz 包含 frames、fields、params。t < 0 为入口，t = 0 车体位姿归零。位置记步前，轮角及速度记本步计算结果，上一行的轮角是本步初值。最后一行到达或越限后的指令不再积分。前缀 gap 留空。各组输入、摘要见 trials.csv。除响应、启动延迟等指定变量外，克隆入口的已执行命令历史。两条分支均从相同种子的时间序列取噪声。
- ROS 的 ros、rep、probe 使用仿真入口原有的三圆规划开关，urdf 和 warm 启用 URDF，warm 和 warm_base 发目标前额外观察 4 秒。recheck 记录一次系统健康未就绪的失败启动。各组仅初始地图相同的同名场景可直接对照。pop_repeat、pop_rep2 与 pop 同参数。实验中保持 /n01/robot_footprint 发布，仿真世界固定判碰轮廓另行对照。
- 仿真记录为 bag、日志、地图、输入和结果。分析程序只读取 result.json 已写完的目录。coverage.csv 为每包话题数量和录制时间，derived 保存控制帧、世界状态及障碍物附近回波计数。动态托盘窗口按真实框外扩 6 cm，高度取地上 5 cm 至 1.27 m，封路时边缘包含墙体，计数不能当作识别率。时间对齐使用录包接收时间，轮廓选不晚于该世界消息的最近一条。轨迹评分 min_clear_m 取候选部分采样位置，不能与当前车身净空画等号。active_sides_flips 为已评估帧中非零承诺方向的符号跳变，存在缓存复用。

在已构建工作区中执行，OUT 指向新的空目录。旁录脚本可在第二个同域终端运行，主批次结束后用 finished 文件结束旁录。禁止将输出重放到实机域。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp OPENBLAS_NUM_THREADS=1
OUT=../n01_runtime/research/reproduce_$(date +%s)
mkdir -p "$OUT"
python3 scripts/run_moving_pairs.py "$OUT/pairs"
python3 scripts/run_asymmetry_screen.py "$OUT/interactions"
python3 scripts/record_sim_splines.py "$OUT" &
recorder=$!
python3 scripts/run_research_stack.py "$OUT/ros" --cases straight symmetric narrow chicane cross pop oncoming rotate
python3 scripts/run_research_stack.py "$OUT/rep" --cases symmetric pop_repeat pop_rep2 pop_near pop_tall pop_early fixed_box perturbed deadend turn_goal slow
python3 scripts/run_research_stack.py "$OUT/probe" --cases pop_mid pop_late pop_dense pop_ideal seal_early seal_tall
python3 scripts/run_research_stack.py "$OUT/urdf" --urdf --cases narrow chicane pop pop_repeat deadend
python3 scripts/run_research_stack.py "$OUT/warm" --urdf --warmup-s 4 --cases straight narrow chicane pop pop_repeat deadend
python3 scripts/run_research_stack.py "$OUT/warm_base" --warmup-s 4 --cases straight pop deadend
touch "$OUT/finished"
wait "$recorder"
python3 scripts/analyze_round2.py "$OUT"
python3 scripts/plot_round2.py "$OUT"
```

首轮 ros/symmetric 的 bag 在录制期被并发读取，SQLite 锁冲突后提前结束。保留该次终态与不完整数据，rep/symmetric 为重录。早期旁录从第一轮对称场景中途开始。脚本可重建场景，不刻意复现录包损坏和偶发的重启失败。原始数据及每个文件校验值见本机 /home/demo/lyy/n01_runtime/research/round2。

最后可运行 `python3 scripts/replay_round2.py "$OUT"`。回放依赖当前配置中的存档轮廓，需与原运行一致。结果目录下的 `provenance` 留存本轮存档轮廓、研究脚本、仿真差异和测试日志。根目录 `sha256sum --check --quiet SHA256SUMS` 校验归档。若要重新分析，请在副本进行，避免改写已校验的派生文件。
