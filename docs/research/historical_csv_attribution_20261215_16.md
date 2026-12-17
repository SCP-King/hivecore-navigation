# 实车指令时间归因

- 按当前行到下一行计时，优先使用单调时钟。每步最多计 0.5 秒，超出部分单列为 telemetry_gap_s。活动时间剔除末尾连续 ARRIVED。
- 轨迹 ID 变化与指令角速度反号仅为路径或侧向切换代理。确认切换需要候选路径遥测，指令 CSV 无法证明旧路径可行性。
- 无法从指令推断实测轮角 q_meas[4] 或底盘实测位移。
- steering_throttle_cmd_loss_s 是指令侧损失时间上界代理，不代表实测位移或可节省时间。转向类包含正常旋转。
- 事件按活动行统计，状态事件可包含暂停行。零活动时长的运行不参与单次占比统计。

## 全部运行（30 次，活动 5467.52 秒）

终态　ARRIVED 26，WAITING_FOR_REPLAN 1，WAITING_FOR_FEEDBACK 2，SAFETY_HOLD 1

事件次数（按运行）　has_waiting_replan 24，has_reversing 14，has_waiting_feedback 13，has_steering_limited_rotation 29

时间（秒）　total_s 5523.62，telemetry_gap_s 0.00，steering_throttle_cmd_loss_s 13.78，steering_limited_rotation_s 107.50，nominal_rotation_s 541.83，steering_throttled_translation_s 69.53

|归因|秒|合并占比|单次中位数|单次均值|
|---|---:|---:|---:|---:|
|localization_feedback|1182.06|21.62%|4.06%|10.32%|
|obstacle_block_safety|2349.12|42.96%|6.85%|13.07%|
|wheel_align_or_steering|718.86|13.15%|29.82%|27.47%|
|normal_motion_or_arrival|1216.70|22.25%|51.19%|49.11%|
|undetermined|0.78|0.01%|0.00%|0.03%|

### 重点运行

|文件|终态|倒车秒|受限旋转秒|轨迹变化|角速度反号|
|---|---|---:|---:|---:|---:|
|run_20261215_112855_point_dbf9c8b6df5b4ea9957a156a35843bc9.csv|ARRIVED|1.92|3.32|110|0|
|run_20261215_114949_point_66fccac7c5ce4f49b03cb456b5b77648.csv|ARRIVED|8.07|3.42|112|1|
|run_20261215_134442_point_9b83790d34ef42c78bef654426a1650c.csv|WAITING_FOR_REPLAN|0.00|1.66|2312|1|
|run_20261215_144951_point_bf977a9e03ab44a2af124e11882d4033.csv|WAITING_FOR_FEEDBACK|2.99|4.68|55|4|
|run_20261215_152828_point_4f537cf3e28240d29c032c3aed13e9f2.csv|ARRIVED|0.00|3.62|14|2|
|run_20261215_152944_point_486b30c81ce4420fa3d6d446e4a23b0d.csv|ARRIVED|0.00|5.82|5|6|
|run_20261215_154153_point_c4f3e33df09c42ed8712b4d9f12ba541.csv|ARRIVED|0.00|5.88|21|6|
|run_20261215_161101_point_0a4388c8cba140cebc9d4d6d51a1668c.csv|SAFETY_HOLD|3.12|1.54|3943|4|
|run_20261215_172253_point_1bbcaccdac7848a5ba21acec2da8ba0f.csv|ARRIVED|0.00|6.48|17|5|
|run_20261215_185229_point_66af4a61c022444bb720e52a817e8bd5.csv|ARRIVED|0.00|5.53|13|4|
|run_20261215_185403_point_d246bd44fc48410aa6b5be6d7575d5ac.csv|ARRIVED|0.00|5.12|20|6|
|run_20261215_192805_point_6b28c55231944a5fa6856da793dc9833.csv|ARRIVED|0.36|14.82|61|6|
|run_20261215_200951_point_af4da6bcfe87413e870ddbced4eaaa47.csv|ARRIVED|0.00|3.50|23|4|
|run_20261215_201103_point_59c6b9d4c3484d7bb34336b94c2cbc97.csv|ARRIVED|3.22|8.06|48|9|
|run_20261215_204558_point_5fd2582fd8d746c3994f0bb28f75efe1.csv|ARRIVED|2.76|5.09|44|11|
|run_20261215_215445_point_843bfc6eea4b41b38a646e90540da647.csv|ARRIVED|0.00|4.41|15|5|
|run_20261215_222853_point_2578640613104ef0aefb86cb546de836.csv|ARRIVED|2.50|3.44|30|8|
|run_20261215_223014_point_2f09896aa48c4215aeda3f840130407b.csv|ARRIVED|0.00|3.60|18|10|
|run_20261215_225054_point_e48b2d38f32049c38c2899a400c1bd92.csv|ARRIVED|0.00|1.44|29|5|
|run_20261215_225830_point_aec9f32f74ca40b6870b39af7caad9ed.csv|ARRIVED|0.00|2.40|36|7|
|run_20261215_233536_point_09b0357848ca483daa16ce76ede03c30.csv|ARRIVED|0.00|0.78|13|4|
|run_20261215_233641_point_de334b5dc1ff4dde83da5d81592e64ad.csv|ARRIVED|6.04|1.46|39|7|
|run_20261215_233829_point_859bcef60a454bc2909d7edd024c3d28.csv|ARRIVED|2.76|1.08|52|8|
|run_20261215_234132_point_f88326f56c2747b0b7e5ec5e91bcf55a.csv|ARRIVED|3.26|1.50|44|4|
|run_20261215_234542_point_56684d854d2a4c73a33d1fc2a55fb3f1.csv|ARRIVED|2.20|0.22|45|6|
|run_20261216_143654_point_cef4eb955cd64f168a789e686ab36673.csv|ARRIVED|0.00|2.22|24|7|
|run_20261216_144417_point_6b003548ce944986aeaaf24fe0d5eb6b.csv|ARRIVED|5.76|2.88|37|4|
|run_20261216_225347_point_51aaa75288ca46ec965dc76296db331c.csv|ARRIVED|0.00|2.06|4|3|
|run_20261216_225607_point_665ab456ec7c4326b69c86ea6416f372.csv|ARRIVED|2.78|1.48|38|6|

## 仅 ARRIVED（26 次，活动 2001.39 秒）

终态　ARRIVED 26

事件次数（按运行）　has_waiting_replan 21，has_reversing 12，has_waiting_feedback 9，has_steering_limited_rotation 26

时间（秒）　total_s 2057.49，telemetry_gap_s 0.00，steering_throttle_cmd_loss_s 12.97，steering_limited_rotation_s 99.62，nominal_rotation_s 483.57，steering_throttled_translation_s 65.98

|归因|秒|合并占比|单次中位数|单次均值|
|---|---:|---:|---:|---:|
|localization_feedback|88.96|4.44%|4.06%|4.56%|
|obstacle_block_safety|183.95|9.19%|6.85%|7.88%|
|wheel_align_or_steering|649.17|32.44%|31.40%|31.41%|
|normal_motion_or_arrival|1078.53|53.89%|53.55%|56.12%|
|undetermined|0.78|0.04%|0.00%|0.03%|

### 重点运行

|文件|终态|倒车秒|受限旋转秒|轨迹变化|角速度反号|
|---|---|---:|---:|---:|---:|
|run_20261215_112855_point_dbf9c8b6df5b4ea9957a156a35843bc9.csv|ARRIVED|1.92|3.32|110|0|
|run_20261215_114949_point_66fccac7c5ce4f49b03cb456b5b77648.csv|ARRIVED|8.07|3.42|112|1|
|run_20261215_152828_point_4f537cf3e28240d29c032c3aed13e9f2.csv|ARRIVED|0.00|3.62|14|2|
|run_20261215_152944_point_486b30c81ce4420fa3d6d446e4a23b0d.csv|ARRIVED|0.00|5.82|5|6|
|run_20261215_154153_point_c4f3e33df09c42ed8712b4d9f12ba541.csv|ARRIVED|0.00|5.88|21|6|
|run_20261215_172253_point_1bbcaccdac7848a5ba21acec2da8ba0f.csv|ARRIVED|0.00|6.48|17|5|
|run_20261215_185229_point_66af4a61c022444bb720e52a817e8bd5.csv|ARRIVED|0.00|5.53|13|4|
|run_20261215_185403_point_d246bd44fc48410aa6b5be6d7575d5ac.csv|ARRIVED|0.00|5.12|20|6|
|run_20261215_192805_point_6b28c55231944a5fa6856da793dc9833.csv|ARRIVED|0.36|14.82|61|6|
|run_20261215_200951_point_af4da6bcfe87413e870ddbced4eaaa47.csv|ARRIVED|0.00|3.50|23|4|
|run_20261215_201103_point_59c6b9d4c3484d7bb34336b94c2cbc97.csv|ARRIVED|3.22|8.06|48|9|
|run_20261215_204558_point_5fd2582fd8d746c3994f0bb28f75efe1.csv|ARRIVED|2.76|5.09|44|11|
|run_20261215_215445_point_843bfc6eea4b41b38a646e90540da647.csv|ARRIVED|0.00|4.41|15|5|
|run_20261215_222853_point_2578640613104ef0aefb86cb546de836.csv|ARRIVED|2.50|3.44|30|8|
|run_20261215_223014_point_2f09896aa48c4215aeda3f840130407b.csv|ARRIVED|0.00|3.60|18|10|
|run_20261215_225054_point_e48b2d38f32049c38c2899a400c1bd92.csv|ARRIVED|0.00|1.44|29|5|
|run_20261215_225830_point_aec9f32f74ca40b6870b39af7caad9ed.csv|ARRIVED|0.00|2.40|36|7|
|run_20261215_233536_point_09b0357848ca483daa16ce76ede03c30.csv|ARRIVED|0.00|0.78|13|4|
|run_20261215_233641_point_de334b5dc1ff4dde83da5d81592e64ad.csv|ARRIVED|6.04|1.46|39|7|
|run_20261215_233829_point_859bcef60a454bc2909d7edd024c3d28.csv|ARRIVED|2.76|1.08|52|8|
|run_20261215_234132_point_f88326f56c2747b0b7e5ec5e91bcf55a.csv|ARRIVED|3.26|1.50|44|4|
|run_20261215_234542_point_56684d854d2a4c73a33d1fc2a55fb3f1.csv|ARRIVED|2.20|0.22|45|6|
|run_20261216_143654_point_cef4eb955cd64f168a789e686ab36673.csv|ARRIVED|0.00|2.22|24|7|
|run_20261216_144417_point_6b003548ce944986aeaaf24fe0d5eb6b.csv|ARRIVED|5.76|2.88|37|4|
|run_20261216_225347_point_51aaa75288ca46ec965dc76296db331c.csv|ARRIVED|0.00|2.06|4|3|
|run_20261216_225607_point_665ab456ec7c4326b69c86ea6416f372.csv|ARRIVED|2.78|1.48|38|6|
