"""Read-only diagnostics for the sensor and navigation data chain."""
from slam_backend_profiles import chain_columns_for

CHAIN_COLUMNS = [
    ("传感器", [
        ("LiDAR", "/livox/lidar", "livox_lidar", "livox_lidar_publisher"),
        ("IMU", "/livox/imu", "livox_imu", "livox_lidar_publisher"),
        ("底盘里程计", "/odom", "odom", "chassis_controller"),
    ]),
    ("预处理 / TF", [
        ("点云预处理", "/livox/lidar/geo_filtered", "input_cloud",
         "lidar_cloud_preprocess_node"),
        ("IMU 互补滤波", "/imu/rpy/filtered", "imu_rpy",
         "complementary_filter_gain_node"),
        ("静态 TF", None, None, "static_tf_publisher_node"),
    ]),
    ("定位", [
        ("PCD 地图", None, "map_loaded", None),
        ("robot_pose", "/robot_pose", "pose", "localization_lite_node"),
        ("loc_status", "/loc_status", "loc_status", "localization_lite_node"),
    ]),
    ("定位适配层", [
        ("n01 pose", "/n01/localization/pose", "n01_pose",
         "n01_localization_adapter"),
        ("n01 status", "/n01/localization/status", "n01_status",
         "n01_localization_adapter"),
    ]),
    ("导航输入桥接", [
        ("cloud", "/cloud", "bridge_cloud", "n01_live_scan_bridge"),
        ("body_pose", "/body_pose", "body_pose", "n01_live_scan_bridge"),
        ("readiness", "/n01/live_navigation/readiness", "readiness",
         "n01_live_scan_bridge"),
        ("静态栅格", "/grid_map/static_occupancy", "nav_static", "n01_static_map"),
        ("动态栅格", "/grid_map/occupancy", "nav_dynamic", "scan_planner_node"),
    ]),
    ("规划", [
        ("全局路径", "/planning/global_path", "global_path", "scan_planner_node"),
        ("局部路径", "/n01/live_navigation/hive2_candidate_path", "plan_path",
         "scan_planner_node"),
    ]),
]


_READY_GATES = (
    ("localization_status_fresh", "loc_status 过期"),
    ("robot_pose_receive_fresh", "/robot_pose 过期"),
    ("odom_receive_fresh", "/odom 过期"),
    ("sensor_extrinsic_ready", "TF 外参未就绪"),
    ("cloud_output_fresh", "/cloud 过期"),
    ("body_pose_live_fresh", "/body_pose 过期"),
)


CHAIN_CSS = """
.chain-wrap{display:grid;grid-template-columns:repeat(auto-fit,minmax(135px,1fr));gap:8px;padding:4px 0;font-size:11px}
.ccol{min-width:0;display:flex;flex-direction:column;gap:5px;background:rgba(15,23,42,.45);border:1px solid rgba(148,163,184,.12);border-radius:8px;padding:7px}
.chead{font-weight:600;font-size:11px;color:#94a3b8;letter-spacing:.02em;padding:0 2px 2px;border-bottom:1px solid rgba(148,163,184,.1)}
.cn{border:1px solid rgba(51,65,85,.8);border-left-width:3px;border-radius:6px;padding:5px 7px;background:rgba(9,14,26,.85);display:flex;flex-direction:column;gap:1px;color:#e2e8f0}
.cn b{font-size:11px;line-height:1.25}
.cn code{font-size:10px;color:#64748b;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.cn small{font-size:10px;color:#94a3b8;line-height:1.25}
.cn .dot{width:7px;height:7px;border-radius:50%;display:inline-block;margin-right:5px;background:#64748b;vertical-align:middle}
.cn.green{border-color:rgba(34,197,94,.35);border-left-color:#22c55e;background:rgba(6,28,20,.45)}
.cn.green .dot{background:#22c55e;box-shadow:0 0 6px rgba(34,197,94,.6)}
.cn.gray{border-color:rgba(51,65,85,.65);border-left-color:#64748b;opacity:.78}
.cn.red{border-color:rgba(239,68,68,.45);border-left-color:#ef4444;background:rgba(38,14,18,.65)}
.cn.red .dot{background:#ef4444;box-shadow:0 0 6px rgba(239,68,68,.6)}
"""


def node_present(state, name: str) -> bool:
    if not name:
        return False
    # 普查行用绝对名（/livox_lidar_publisher），CHAIN_COLUMNS 里写的是短名；
    # 不归一化会导致“节点在但无数据”永远判不出来。
    target = name if name.startswith("/") else "/" + name
    with state.lock:
        rows = list(state.node_rows)
    return any(r.get("name") == target and int(r.get("count", 0)) > 0 for r in rows)


class DataChain:
    def __init__(self, state, profile, backend, mode, paths_live):
        self.state = state
        self.profile = profile
        self.backend = backend
        self.mode = mode
        self.paths_live = paths_live

    def _publisher_count(self, topic: str) -> int:
        """当前 DDS 图上该话题的发布者数量（0=无发布者，>1=多源）。"""
        if not topic:
            return 0
        with self.state.lock:
            pub = self.state.topic_pubs.get(topic)
        return 0 if pub is None else len(pub)

    def _readiness_blockers(self) -> list[str]:
        """桥接 readiness（0.5 s 周期）里第一个失守的上游门控，用于解释桥接行为红色。"""
        age = self.state.age_of("readiness")
        if age is None or age > 2.0:
            return []
        with self.state.lock:
            data = dict(self.state.readiness or {})
        return [txt for k, txt in _READY_GATES if data.get(k) is False]

    def _chain_limit(self, key: str) -> float:
        """每个链条节点的“新鲜”阈值。

        传感器/位姿/桥接是连续流 → 1 s；规划输出按“当前是否处于规划周期”
        自适应：运动中局部路径要求 2 s、全局路径 10 s，空闲时放宽到 300 s，
        避免把一条已就绪的一次性规划结果误标成红色。
        """
        if key == "plan_path":
            return 2.0 if self.state.plan_active else 300.0
        if key == "global_path":
            # /planning/global_path 是一次性锁存结果：scan_replan_fsm 只在
            # plan/replan 事件发布一次（transient_local），执行期间不刷新，
            # 也从不发空 Path。按接收 age 判过期会让它在下发目标约 10 s 后
            # 永久变红。“任务进行中/空闲”交给 _chain_state 用局部路径活动判定。
            return float("inf")
        if key == "readiness":
            return 2.0          # 桥接诊断 0.5 s 周期
        return 1.0

    def _chain_state(self, topic, key, node):
        if key == "map_loaded":
            if not self.state.loc.get("map_loaded"):
                return "gray", "未加载"
            key = self.profile.loc_status_key
            status_age = self.state.age_of(key)
            if status_age is None:
                return "red", f"已加载 · {key} 无数据"
            if status_age > (4.0 if key == "fast_lio_relocalization" else 3.0):
                return "red", f"已加载 · {key} 过期"
            return "green", "已加载"
        if topic is None:
            if node and node_present(self.state, node):
                return "green", "已运行"
            return "gray", "未启动"

        age = self.state.age_of(key) if key else None
        # 锁存型一次性结果：/grid_map/static_occupancy 只在启动时发布一次
        # （TRANSIENT_LOCAL），收到即长期有效，不能按 1 s 判过期。
        if key == "nav_static":
            if age is None:
                return "gray", "未收到静态地图"
            return "green", "已加载（锁存）"

        # 全局路径：锁存快照 + 由局部路径活动状态判断“任务是否还在进行”。
        # trajectory_monitor 在轨迹活动期间以 4 Hz 回放候选路径，清空时发一条
        # 空 Path；所以 plan_active/plan_pending 才是可靠的任务进行中信号。
        if key == "global_path":
            if self.state.global_pending or self.state.plan_pending:
                return "gray", "空闲 · 已下发目标，等待规划"
            # 锁存位 + 心跳/局部路径回放同时成立才算“任务中”，与导航页/地图一致，
            # 避免导航栈停止后这里仍绿“已锁存”。
            nav_live, plan_live = self.paths_live()
            if (self.state.global_active and self.state.plan_active
                    and nav_live and plan_live):
                return "green", (f"已锁存 · 最近 {age:.0f} s 前"
                                 if age is not None else "已锁存")
            if age is None:
                return "gray", "空闲 · 无活动目标"
            if self.state.global_stale and age <= 3.0:
                return "gray", "空闲 · 轨迹已清空"
            return "gray", f"空闲 · 最近 {age:.0f} s 前"

        # 局部路径是“一次性结果 + 活动期连续流”的混合体：空闲期没有活动候选，
        # 既不是新鲜、也不是故障，如实显示“空闲”，避免误绿/误红。
        if key == "plan_path":
            if not self.state.plan_active:
                if age is None:
                    return "gray", "空闲 · 无活动目标"
                if self.state.plan_pending:
                    return "gray", "空闲 · 已下发目标，等待规划"
                if self.state.plan_stale and age <= 3.0:
                    # 轨迹监视器清空轨迹时会发一条空 Path，age 因此被刷新；
                    # 这里显式说明是“清空”而不是“刚收到新路径”。
                    return "gray", "空闲 · 轨迹已清空"
                return "gray", f"空闲 · 最近 {age:.0f} s 前"

        limit = self._chain_limit(key) if key else 1.0
        pn = self._publisher_count(topic)
        note = ""
        if key in ("bridge_cloud", "body_pose"):
            blockers = self._readiness_blockers()
            if blockers:
                note = " · " + "、".join(blockers[:2])
        if age is None:
            if pn:
                return "red", (f"{pn} 个发布者，无数据{note}" if pn > 1
                               else f"发布者在，无数据{note}")
            if node and node_present(self.state, node):
                return "red", f"节点在 · 无发布者{note}"
            return "gray", "未启动"
        if pn > 1:
            return "red", f"多源发布者 {pn} · {age:.1f} s"
        if age <= limit:
            rate = self.state.rate_of(key) if key else 0.0
            txt = f"{age * 1000:.0f} ms" if age < 1.0 else f"{age:.1f} s"
            rate_txt = f"{rate:.0f} Hz · " if rate >= 1.0 else ""
            return "green", f"{rate_txt}{txt}"
        return "red", f"过期 {age:.1f} s{note}"

    def html(self) -> str:
        columns = []
        chain = chain_columns_for(self.backend, self.mode, CHAIN_COLUMNS)
        for idx, (title, nodes) in enumerate(chain, start=1):
            cells = []
            for label, topic, key, node in nodes:

                cls, detail = self._chain_state(topic, key, node)
                topic_txt = f"<code>{topic}</code>" if topic else ""
                cells.append(
                    f'<div class="cn {cls}"><div><span class="dot"></span>'
                    f'<b>{label}</b></div>{topic_txt}<small>{detail}</small></div>')
            columns.append(
                f'<div class="ccol"><div class="chead">{idx}. {title}</div>'
                + "".join(cells) + "</div>")
        return (
            f'<div class="chain-wrap">{"".join(columns)}</div>'
            '<div style="font-size:11px;color:#64748b;margin-top:4px">'
            '● 绿=数据活跃 · ● 灰=未启动/空闲 · ● 红=节点在但数据缺失或过期</div>')

    def hint(self) -> str:
        mode = self.mode
        if mode == "mapping":
            return '离线建图进行中；结束保存PCD后进入定位'
        chain = chain_columns_for(self.backend, mode, CHAIN_COLUMNS)
        topics = {key: topic for _, rows in chain for _, topic, key, _ in rows if topic}
        input_topic = topics["input_cloud"]
        checks = [
            ("/livox/lidar", "livox_lidar", "启动 Livox 驱动（定位数据链）"),
            ("/livox/imu", "livox_imu", "检查 Livox IMU/驱动"),
            (input_topic, "input_cloud", "检查定位输入点云"),
            ("/imu/rpy/filtered", "imu_rpy", "启动 IMU 互补滤波"),
            ("/odom", "odom", "检查底盘里程计"),
            ("/robot_pose", "pose", "加载 PCD、重定位并进入 tracking"),
            ("/loc_status", "loc_status", "确认定位节点在 tracking"),
            (topics.get("fast_lio_relocalization"), "fast_lio_relocalization", "检查自研重定位状态"),
            ("/n01/localization/pose", "n01_pose", "启动定位适配层"),
            ("/n01/localization/status", "n01_status", "启动定位适配层"),
            ("/cloud", "bridge_cloud", "启动导航桥接"),
            ("/body_pose", "body_pose", "启动导航桥接并确认 anchor"),
            ("/planning/global_path", "global_path", "启动导航并发送目标"),
            ("/n01/live_navigation/hive2_candidate_path", "plan_path",
             "等待规划器产生局部路径"),
        ]
        if not self.state.loc.get("map_loaded"):
            return "下一步：加载 PCD 地图"
        for topic, key, action in checks:
            if key not in topics:
                continue
            # 与链路卡使用同一判据：只有“红”才算断点。规划输出空闲时是灰，
            # 一次性锁存的全局路径也不能按 age 判过期，否则会给出错误的“下一步”。
            cls, detail = self._chain_state(topic, key, None)
            if cls == "red":
                return f"下一步：{action}（{topic} {detail}）"
            if self.state.age_of(key) is None and key not in ("plan_path", "global_path"):
                return f"下一步：{action}（{topic} 无数据）"
        return "数据链路完整，可以启动导航。"
