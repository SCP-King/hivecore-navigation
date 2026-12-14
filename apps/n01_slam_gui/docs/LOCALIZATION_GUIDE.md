# SLAM3D Lite 定位操作速查

完整流程及安全说明见 `GUI_USER_MANUAL.md`。

## 启动定位 desk

先确认建图节点未运行，再执行：

```bash
cd /home/demo/lyy/hivecore-navigation
bash scripts/runtime/start_localization_stack.sh
```

N-01 启动入口使用 `slam3d_20261207`，启动 Lite 定位、IMU 互补滤波、点云预处理和导航适配器。底盘 RSP 提供机器人模型和安装 TF。启动前确认底盘 RSP 已就绪，且辅助组件没有重复运行。

## GUI 检查

1. “状态与地图”页确认定位节点在位。
2. `map_loaded` 为 true，`map_path` 指向正确 PCD。
3. 上游 `/livox/lidar/geo_filtered` 有持续数据。
4. 定位会话进入 Relocalization。

## 地图与初始位姿

- 更换地图时，先确保 `map_path` 参数正确，再调用 `load_map`。
- 在“操作台”填写地图坐标下的 x、y（米）、yaw（度），点击“发布”。
- 适配器将 `/initialpose` 换算到 SLAM 的 LiDAR 跟踪帧。N-01 配置启用了 `initial_pose_force_relocalization_enable`，收到初始位姿后进入重定位。

## 重定位与 Tracking

以 `reloc_ok=true` 且 `reloc_fitness` 满足当前实际配置阈值作为重定位通过条件。已核对的 `/home/demo/lyy/slam3d_20261207` 配置阈值为 `0.030`，但现场应以运行节点实际参数为准。

连续 3 帧重定位通过后自动进入 Tracking。随后检查：

```bash
ros2 topic echo /loc_status --once
ros2 topic hz /robot_pose
ros2 topic info /robot_pose --verbose
```

Tracking 与 `reloc_ok` 是不同字段：进入 Tracking 不会自动将 `reloc_ok` 变成 true。不要为了使导航 READY 而伪造状态或绕过质量门控。

## 停止

调用 `deactivate_localization` 会停止定位位姿、TF 和地图输出。确认下游系统已准备好接受这些输出停止后再操作。
