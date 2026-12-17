#!/usr/bin/env python3
"""Contract checks for mapping + bag recording as one lifecycle."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / "slam_lite_gui.py").read_text()
supervisor = (ROOT / "process_supervisor.py").read_text()
config = (ROOT / "gui_config.py").read_text()
launcher = (ROOT / "run_slam_lite_gui.sh").read_text()
bag_topic_block = config.split("_DEFAULT_BAG_TOPICS = (", 1)[1].split(")", 1)[0]

topics = [
    "/livox/lidar", "/livox/imu", "/livox/lidar/geo_filtered",
    "/imu/data", "/imu/rpy/filtered", "/odom",
    "/tf", "/tf_static", "/robot_pose", "/mapping_status", "/cloud_map",
    "/n01/fast_lio/odometry",
    "/n01/fast_lio/relocalization_status",
]
checks = {
    "bag topic set": all(t in config for t in topics),
    "bag dir/path": "MAPPING_BAG_DIR" in supervisor and 'bag_{stamp}' in supervisor,
    "start mapping starts bag": "if mode == \"mapping\" and record_bag:" in supervisor
                                 and "if not self.start_bag():" in supervisor,
    "bag failure blocks desk": "建图 bag 录制启动失败；不会继续启动建图 desk" in supervisor,
    "desk failure stops bag": "建图 desk 启动失败，停止同时启动的 bag 录制" in supervisor,
    "stop motion and bag before desk": (
        '("execution", "bag", "desk", "rviz", "nav_rviz", "foxglove")' in supervisor),
    "mapping close saves first": "_close_mapping_session" in source
                                and "PROCS.deactivate_mapping" in source,
    "mapping close stops bag": 'await asyncio.to_thread(PROCS.stop, "bag")' in source,
    "stop desk mapping path": "_close_mapping_session" in source,
    "desk exit stops orphan bag": "同步停止 bag 录制，避免孤儿录包" in supervisor,
    "shutdown saves mapping and stops bag": "退出前建图 PCD 已保存" in source
                                            and 'PROCS.stop("bag")' in source,
    "bag env preserved in launcher": "N01_MAPPING_BAG_DIR N01_MAPPING_BAG_TOPICS" in launcher,
    "no actuator topic recorded": "/cmd_vel" not in bag_topic_block,
    "no derived FAST-LIO point clouds recorded": all(
        f'"{topic}"' not in bag_topic_block for topic in (
            "/n01/fast_lio/map", "/n01/fast_lio/cloud_registered",
            "/n01/fast_lio/cloud_registered_body")),
}
failed = []
for name, ok in checks.items():
    print(("PASS " if ok else "FAIL ") + name)
    if not ok:
        failed.append(name)
def test_contract_checks():
    assert not failed, failed


if __name__ == "__main__":
    raise SystemExit(1 if failed else 0)
