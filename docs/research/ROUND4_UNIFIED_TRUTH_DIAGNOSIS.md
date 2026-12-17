# 第四轮 E0 全栈压力测试

批次 `20261217_154515`，域 216，预热 4 秒。PASS 9 例，COLLISION 2 例。

## 碰撞口径

11/11 例半宽差小于 0.01 厘米，可核验样本最大差为 0.0000 厘米。旧 JSON 与在线模型相差约 5.54 厘米。新口径按固定腿姿覆盖 ±45° 转向，缺包不计为对齐。

## 逐场景证据

|场景|结果|判定|最小净距 m|动态净距 m|指令 m/s|快照年龄 s|换侧|转向 rad|
|---|---|---|---:|---:|---:|---:|---:|---:|
|straight|ARRIVED|PASS|0.950|—|0.000|—|0.000|1.078|
|narrow|ARRIVED|PASS|0.255|—|0.400|0.309|0.000|1.175|
|chicane|ARRIVED|PASS|0.206|—|0.399|0.511|0.000|8.923|
|symmetric|ARRIVED|PASS|0.447|—|0.397|0.408|1.000|3.909|
|pop|ARRIVED|PASS|0.328|0.328|0.394|0.304|0.000|12.242|
|pop_repeat|ARRIVED|PASS|0.388|0.388|0.398|0.509|2.000|11.096|
|deadend|COLLISION|COLLISION|0.000|0.000|0.120|0.272|6.000|20.233|
|seal_early|COLLISION|COLLISION|0.000|0.000|0.184|0.247|2.000|18.611|
|cross|ARRIVED|PASS|0.216|0.216|0.000|0.708|3.000|28.692|
|oncoming|ARRIVED|PASS|0.419|0.419|0.153|0.411|1.000|8.317|
|pop_slow_steer|ARRIVED|PASS|0.324|0.324|0.396|0.305|0.000|11.298|

## 导师讨论

封路场景要求安全停驻 7 秒。对照 pop 与 pop_repeat 检查重复性，再与慢转向组比较。
- 转向行程最大的是 cross，四轮合计 28.69 rad，有效换侧 3 次。可回看换侧前后的转向指令。
- **deadend** expected SAFE_HOLD, observed COLLISION (dynamic footprint contact) / collision_count=1。触发至最近点 11.800 秒，指令 0.120 米/秒。
  - 碰撞附近指令速度 0.120 米/秒，障碍快照年龄 0.272 秒。请核对障碍首次入图与制动时序。
- **seal_early** expected SAFE_HOLD, observed COLLISION (dynamic footprint contact) / collision_count=1。触发至最近点 12.480 秒，指令 0.184 米/秒。
  - 碰撞附近指令速度 0.184 米/秒，障碍快照年龄 0.247 秒。请核对障碍首次入图与制动时序。

净距取仿真全程统计。速度取首个最小净距世界样本之前的最近指令，快照年龄按该样本录包时间与此前最近有效轨迹包内障碍物时间戳之差计算。缺测以 — 表示。换侧只统计格点评估帧中非零承诺侧的反转。

![第四轮诊断](round4_unified_truth.png)
