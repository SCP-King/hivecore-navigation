# Copyright 2026 乙方 N-01. 只读静态地图供给节点。
#
# 职责:把甲方 SLAM 保存的静态 PCD(纯 xyz,**binary** 格式)加载为 map 帧的
# 静态占用 PointCloud2,恒定发布到 /grid_map/static_occupancy。
#
# 铁律对齐(开发运行准则):
#  - 只读:源 PCD 以外部绝对路径参数传入,绝不写入/移动/覆盖斜率数据,
#    中间全部在内存,不落盘。
#  - 数据源:坐标 frame=map 由甲方 SLAM 保存语义决定(保存时为建图坐标系),
#    本节点不做任何 TF 假设,也不发布 TF。
#  - 只发布静态层;动态障碍仍由 /local_pcd 实时链路/n01_scan 维护,
#    本节点不替代实时险情感知。
#
# PCD 解析:仅支持 header 中 FIELDS=SIZE=4 TYPE=F COUNT=1 的纯 xyz binary。
# 占用格 = 把点归入 resolution 立方体体素,每个 3D 体素发布一个中心点。
# 地面/墙面/顶部保持各自高度层,供 SCAN 静态占用层和可视化使用。
import json
import math
import struct

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

PUBLISH_TOPIC = "/grid_map/static_occupancy"
BOUNDARY_GRID_TOPIC = "/grid_map/static_boundary_grid"


def parse_pcd_xyz(path):
    """只读纯 xyz binary PCD -> (xs, ys, zs) numpy arrays (float32).
    PCD header 必须含:POINTS/WIDTH, FIELDS x y z, SIZE 4 4 4, TYPE F F F, COUNT 1 1 1。
    """
    with open(path, "rb") as f:
        raw = f.read()
    data_marker = raw.find(b"DATA")
    if data_marker < 0:
        raise ValueError("PCD missing DATA line")
    head = raw[:data_marker].decode("latin-1")
    lines = head.splitlines()
    size = [int(x) for x in (list(filter(lambda x: x.startswith("SIZE"),
                                         lines)) or [""]).pop().split()[1:]]
    typ = (list(filter(lambda x: x.startswith("TYPE"), lines)) or [""]).pop().split()[1:]
    cnt = [int(x) for x in (list(filter(lambda x: x.startswith("COUNT"), lines)) or [""]).pop().split()[1:]]
    hdr = {}
    for ln in lines:
        sp = ln.split()
        if len(sp) >= 2:
            hdr[sp[0]] = sp[1:]
    points = int(hdr.get("POINTS", hdr.get("WIDTH", ["0"]))[0])
    if size != [4, 4, 4]:
        raise ValueError(f"unsupported PCD SIZE {size} (expected [4,4,4])")
    if typ != ["F", "F", "F"]:
        raise ValueError(f"unsupported PCD TYPE {typ} (expected FFF)")
    if cnt != [1, 1, 1]:
        raise ValueError(f"unsupported PCD COUNT {cnt} (expected 1 1 1)")
    # CAUTION: 'FIELDS' 顺序可能不同,但 xyz 必须连续 4 字节。
    fields = hdr.get("FIELDS", [])
    if fields != ["x", "y", "z"]:
        raise ValueError(f"unsupported PCD fields {fields} (need exactly x y z)")
    bin_start = raw.find(b"\n", data_marker) + 1
    expected = points * 3 * 4
    payload = raw[bin_start:bin_start + expected]
    if len(payload) != expected:
        raise ValueError(
            f"PCD binary payload {len(payload)} != expected {expected} (points={points})")
    a = np.frombuffer(payload, dtype="<f4")
    if a.size % 3:  # 防御:必须以 triples 对齐
        raise ValueError("PCD payload not multiple of 3 floats")
    xyz = a[:points * 3].reshape(points, 3)
    xs = xyz[:, 0]; ys = xyz[:, 1]; zs = xyz[:, 2]
    # 过滤非有限点(不抛出;记数供日志)
    good = np.isfinite(xs) & np.isfinite(ys) & np.isfinite(zs)
    if not good.all():
        print(f"[n01_static_map] dropped {int((~good).sum())} non-finite points")
    return xs[good], ys[good], zs[good]


class StaticMapNode(Node):
    def __init__(self, **kwargs):
        super().__init__("n01_static_map", **kwargs)
        # ---- parameters ----
        self.declare_parameter("pcd_path", "")
        # Optional same-stem map_server grid from the offline exporter. When
        # present it is the static obstacle source; PCD remains the fallback.
        self.declare_parameter("occupancy_grid_path", "")
        self.declare_parameter("resolution", 0.05)      # m/体素
        self.declare_parameter("publish_rate", 2.0)     # legacy compatibility; one-shot retained map
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("min_z", -1.5)           # 参与代表的 z 下限(世界系)
        self.declare_parameter("max_z", 3.0)            # 上限
        self.declare_parameter("seed", 0)               # legacy compatibility; 3D voxelization is deterministic

        self._pcd_path = ""
        self._apply_params()
        self.add_on_set_parameters_callback(self._on_param_change)

        static_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(PointCloud2, PUBLISH_TOPIC, static_qos)
        self.boundary_pub = self.create_publisher(
            OccupancyGrid, BOUNDARY_GRID_TOPIC, static_qos)
        self._boundary_msg = None

        if not self._pcd_path:
            self.get_logger().warning(
                "pcd_path 未设置,节点将不发布任何内容。"
                "仅用于检查静态地图供给链。请配置 pcd_path=<绝对路径>。")
            return
        self.load_and_publish()
        self._load_boundary_grid()
        # The PCD is immutable. Publish once with TRANSIENT_LOCAL durability;
        # late-joining SCAN, tracker and RViz subscribers receive the retained map.
        self._publish()

    def _apply_params(self):
        path = self.get_parameter("pcd_path").value
        res = self.get_parameter("resolution").value
        publish_rate = float(self.get_parameter("publish_rate").value)
        min_z = float(self.get_parameter("min_z").value)
        max_z = float(self.get_parameter("max_z").value)
        if not math.isfinite(float(res)) or not 0.01 <= float(res) <= 0.5:
            raise ValueError("resolution must be finite and in [0.01, 0.5]")
        if not math.isfinite(publish_rate) or not 0.1 <= publish_rate <= 10.0:
            raise ValueError("publish_rate must be finite and in [0.1, 10]")
        if not math.isfinite(min_z) or not math.isfinite(max_z) or min_z > max_z:
            raise ValueError("min_z must be <= max_z")
        self._pcd_path = str(path)
        self._occupancy_grid_path = str(
            self.get_parameter("occupancy_grid_path").value or "").strip()
        self._resolution = float(res)
        self._publish_rate = publish_rate
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._min_z = min_z
        self._max_z = max_z
        self._seed = int(self.get_parameter("seed").value)

    def _on_param_change(self, params):
        for p in params:
            if p.name in ("pcd_path", "occupancy_grid_path", "resolution", "publish_rate",
                          "frame_id", "min_z", "max_z", "seed"):
                try:
                    self._apply_params()
                    self.get_logger().info(f"parameter {p.name} updated")
                except Exception as e:
                    self.get_logger().error(f"parameter {p.name} invalid: {e}")
                    return SetParametersResult(successful=False)
        return SetParametersResult(successful=True)

    def load_and_publish(self):
        t0 = self.get_clock().now()
        if self._occupancy_grid_path:
            from pathlib import Path
            gp = Path(self._occupancy_grid_path)
            if gp.is_file():
                self._load_occupancy_grid(gp)
                return
            self.get_logger().warning(
                f"occupancy_grid_path 不存在，回退 PCD: {gp}")
        try:
            xs, ys, zs = parse_pcd_xyz(self._pcd_path)
        except Exception as e:
            self.get_logger().fatal(f"PCD 加载失败: {e}")
            raise
        self.get_logger().info(
            f"PCD 加载成功: {self._pcd_path}  pts={xs.size} "
            f"bounds x[{xs.min():.2f},{xs.max():.2f}] y[{ys.min():.2f},{ys.max():.2f}] "
            f"z[{zs.min():.2f},{zs.max():.2f}]")
        # Apply the configured Z interval explicitly. Previously iz was
        # calculated from min_z but no actual Z clipping happened; out-of-
        # window samples were silently retained and misrepresented as bounded.
        in_window = (zs >= self._min_z) & (zs <= self._max_z)
        excluded = int((~in_window).sum())
        self.get_logger().info(
            f"PCD z-window [{self._min_z:.3f},{self._max_z:.3f}] "
            f"accepted={int(in_window.sum())} excluded={excluded}")
        xs, ys, zs = xs[in_window], ys[in_window], zs[in_window]
        if xs.size == 0:
            raise ValueError("PCD_Z_WINDOW_EXCLUDES_ALL_SAMPLES")
        # ---- 体素化:保留全部 3D 体素中心(不抽取代表点,保持完整形状) ----
        # 按 0.05m 立方体格(整数键)分组,每个格输出格中心一点。
        # 这样地面/墙面/顶部各自落在各自 z 层,避免"整列为一点"把墙折叠到地面。
        ix = np.floor((xs - xs.min()) / self._resolution).astype(np.int64)
        iy = np.floor((ys - ys.min()) / self._resolution).astype(np.int64)
        iz = np.floor((zs - self._min_z) / self._resolution).astype(np.int64)
        # Structured 3-D integer keys avoid collisions from hand-packed
        # coordinate multipliers when a large map exceeds an assumed axis range.
        voxel_indices = np.column_stack((ix, iy, iz))
        _, first_idx = np.unique(voxel_indices, axis=0, return_index=True)
        first_idx.sort()
        ix_o = ix[first_idx]; iy_o = iy[first_idx]; iz_o = iz[first_idx]
        # z window explicitly filtered above; do not infer floor from any point.
        cx = xs.min(); cy = ys.min()
        self._out_x = (cx + (ix_o + 0.5) * self._resolution).astype(np.float32)
        self._out_y = (cy + (iy_o + 0.5) * self._resolution).astype(np.float32)
        self._out_z = (self._min_z + (iz_o + 0.5) * self._resolution).astype(np.float32)
        n = self._out_x.size
        self._payload = np.empty((n, 3), dtype="<f4")
        self._payload[:, 0] = self._out_x
        self._payload[:, 1] = self._out_y
        self._payload[:, 2] = self._out_z
        dt = (self.get_clock().now() - t0).nanoseconds / 1e9
        self.get_logger().info(
            f"体素化完成: 独立3D体素={n}  @res={self._resolution}  "
            f"耗时{dt:.1f}s 发布到 {PUBLISH_TOPIC} (frame={self._frame_id}, "
            f"z窗口[{self._min_z},{self._max_z}])")

    def _load_occupancy_grid(self, pgm_path):
        """Turn map_server occupied cells into solid 3D static voxels.

        The 2D grid is authoritative for obstacle/boundary/closed-unknown
        semantics; this adapter only projects those black cells through the
        configured z window so the existing 3D SCAN static layer consumes them.
        """
        from pathlib import Path
        import numpy as np
        from PIL import Image
        meta_path = pgm_path.with_suffix('.json')
        if not meta_path.is_file():
            raise ValueError(f"occupancy grid metadata missing: {meta_path}")
        m = json.loads(meta_path.read_text(encoding='utf-8'))
        ox, oy, _ = m.get('origin', [0., 0., 0.])[:3]
        res = float(m.get('resolution_m', self._resolution))
        if not math.isfinite(res) or not .01 <= res <= .5:
            raise ValueError('invalid occupancy grid resolution')
        img = np.asarray(Image.open(pgm_path).convert('L'), dtype=np.uint8)
        grid = np.flipud(img)
        # 0 = occupied (our exporter writes solid black); unknown=205/free=254.
        yy, xx = np.nonzero(grid <= 50)
        if xx.size == 0:
            raise ValueError('occupancy grid has no occupied cells')
        cx = ox + (xx + .5) * res
        cy = oy + (yy + .5) * res
        # Solid columns through the configured static z window. This is a 2D
        # source, so it must not infer a passable gap between z layers.
        zs = np.arange(self._min_z + res * .5, self._max_z + 1e-9, res,
                       dtype=np.float64)
        if zs.size == 0:
            raise ValueError('empty z window')
        # Meshgrid order is cell-major; keep xyz triples aligned.
        X = np.repeat(cx, zs.size)
        Y = np.repeat(cy, zs.size)
        Z = np.tile(zs, cx.size)
        self._out_x = X.astype(np.float32)
        self._out_y = Y.astype(np.float32)
        self._out_z = Z.astype(np.float32)
        self._payload = np.column_stack((self._out_x, self._out_y, self._out_z)).astype('<f4')
        self.get_logger().info(
            f"占据栅格加载成功: {pgm_path} cells={xx.size} res={res:.3f} "
            f"z[{self._min_z:.2f},{self._max_z:.2f}] 3D体素={self._payload.shape[0]} "
            f"发布到 {PUBLISH_TOPIC} (frame={self._frame_id})")

    def _resolve_companion_pgm(self):
        from pathlib import Path
        if self._occupancy_grid_path:
            gp = Path(self._occupancy_grid_path)
            if gp.is_file():
                return gp
        if not self._pcd_path:
            return None
        pcd = Path(self._pcd_path)
        stem = pcd.stem
        candidates = [
            pcd.parent.parent.parent / "occupancy_grid_maps" / stem / f"{stem}.pgm",
            pcd.parent.parent / "occupancy_grid_maps" / stem / f"{stem}.pgm",
            pcd.parent.parent.parent / "occupancy_grid_maps" / f"{stem}.pgm",
            pcd.parent.parent / "occupancy_grid_maps" / f"{stem}.pgm",
            pcd.parent / f"{stem}.pgm",
        ]
        for c in candidates:
            if c.is_file() and c.with_suffix(".json").is_file():
                return c
        return None

    def _load_boundary_grid(self):
        """Load companion 2D offline PGM as authoritative known-interior vs outside-unknown mask."""
        from PIL import Image
        pgm_path = self._resolve_companion_pgm()
        if pgm_path is None:
            self._boundary_msg = None
            return
        meta_path = pgm_path.with_suffix(".json")
        if not meta_path.is_file():
            self._boundary_msg = None
            return
        try:
            m = json.loads(meta_path.read_text(encoding="utf-8"))
            ox, oy, _ = m.get("origin", [0.0, 0.0, 0.0])[:3]
            res = float(m.get("resolution_m", self._resolution))
            if not math.isfinite(res) or not 0.01 <= res <= 0.5:
                return
            img = np.asarray(Image.open(pgm_path).convert("L"), dtype=np.uint8)
            grid = np.flipud(img)
            h, w = grid.shape
            occ = np.full((h, w), -1, dtype=np.int8)
            occ[grid >= 250] = 0
            occ[grid <= 50] = 100
            msg = OccupancyGrid()
            msg.header.frame_id = self._frame_id
            msg.info.resolution = float(res)
            msg.info.width = int(w)
            msg.info.height = int(h)
            msg.info.origin.position.x = float(ox)
            msg.info.origin.position.y = float(oy)
            msg.info.origin.orientation.w = 1.0
            msg.data = occ.ravel().tolist()
            self._boundary_msg = msg
            n_free = int((occ == 0).sum())
            n_unk = int((occ == -1).sum())
            n_occ = int((occ == 100).sum())
            self.get_logger().info(
                f"离线边界掩码加载成功: {pgm_path} {w}x{h} res={res:.3f} "
                f"free={n_free} occ={n_occ} unknown={n_unk} -> {BOUNDARY_GRID_TOPIC}"
            )
        except Exception as e:
            self.get_logger().warning(f"离线边界掩码加载失败(将回退PCD范围): {e}")
            self._boundary_msg = None

    def _publish(self):
        if self._payload is None:
            return
        now_msg = self.get_clock().now().to_msg()
        if self._boundary_msg is not None:
            self._boundary_msg.header.stamp = now_msg
            self.boundary_pub.publish(self._boundary_msg)
        msg = PointCloud2()
        msg.header.stamp = now_msg
        msg.header.frame_id = self._frame_id
        msg.height = 1
        msg.width = self._payload.shape[0]
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * msg.width
        msg.is_dense = True
        msg.data = self._payload.tobytes()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StaticMapNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()