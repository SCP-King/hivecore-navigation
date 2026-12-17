"""Build Plotly 3D scene data (solid architectural mesh or raw point cloud) without NiceGUI/ROS."""

import math

import numpy as np


_BACKGROUND = "#0b1120"
_CAMERA_REVISION = "n01-3d-camera"
_BOX = np.array([
    [-0.58, -0.285, 0], [0.58, -0.285, 0],
    [0.58, 0.285, 0], [-0.58, 0.285, 0],
    [-0.58, -0.285, 0.78], [0.58, -0.285, 0.78],
    [0.58, 0.285, 0.78], [-0.58, 0.285, 0.78],
])
_BOX_LINES = ((0, 1, 2, 3, 0), (4, 5, 6, 7, 4), (0, 4), (1, 5), (2, 6), (3, 7))
# 10 triangles per extruded box (4 side walls + top face; bottom hidden on floor)
_BOX_TRIS = (
    (0, 1, 5), (0, 5, 4),  # front
    (1, 2, 6), (1, 6, 5),  # right
    (2, 3, 7), (2, 7, 6),  # back
    (3, 0, 4), (3, 4, 7),  # left
    (4, 5, 6), (4, 6, 7),  # top
)
_SOLID_LIGHTING = dict(ambient=0.62, diffuse=0.82, roughness=0.72, specular=0.18, fresnel=0.1)
_FLOOR_LIGHTING = dict(ambient=0.80, diffuse=0.55, roughness=0.90, specular=0.05)
_LIGHT_POS = dict(x=120, y=180, z=260)


def _rows(points, dimensions, dtype):
    if points is None:
        return np.empty((0, dimensions), dtype=dtype)
    array = np.asarray(points, dtype=dtype)
    if array.ndim != 2 or array.shape[1] < dimensions:
        return np.empty((0, dimensions), dtype=dtype)
    return array[:, :dimensions]


def downsample_xyz(points, max_points):
    """Keep finite XYZ rows and take a deterministic stride through them."""
    xyz = _rows(points, 3, np.float32)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if max_points <= 0 or len(xyz) <= max_points:
        return xyz[:max(0, max_points)]
    return xyz[np.linspace(0, len(xyz), max_points, endpoint=False, dtype=np.intp)]


def _trace(name, mode, x, y, z, **style):
    return dict(type="scatter3d", uid=name.replace(" ", "-"), name=name, mode=mode,
                x=x, y=y, z=z, **style)


def _mesh_trace(name, x, y, z, i, j, k, color, opacity=1.0, lighting=None):
    return dict(
        type="mesh3d", uid=name.replace(" ", "-"), name=name,
        x=x, y=y, z=z, i=i, j=j, k=k,
        color=color, opacity=opacity, flatshading=True,
        lighting=lighting or _SOLID_LIGHTING, lightposition=_LIGHT_POS,
        showlegend=True, hoverinfo="name",
    )


def _line(name, points, height, color, width):
    xy = _rows(points, 2, float)
    xy = xy[np.isfinite(xy).all(axis=1)]
    if len(xy) < 2:
        return None
    keep = np.r_[True, np.any(xy[1:] != xy[:-1], axis=1)]
    x, y = xy[keep].T.tolist()
    return _trace(name, "lines", x, y, [height] * len(x), line=dict(color=color, width=width))


def _robot_wireframe(pose, ground_z):
    x, y, yaw = pose
    cosine, sine = math.cos(yaw), math.sin(yaw)
    arrow = [(0, 0, 0.78), (0.91, 0, 0.78), (0.73, 0.11, 0.78),
             (0.91, 0, 0.78), (0.73, -0.11, 0.78)]
    segments = [*(_BOX[list(indices)] for indices in _BOX_LINES), arrow]
    xs, ys, zs = [], [], []
    for segment in segments:
        for dx, dy, dz in segment:
            xs.append(float(x + cosine * dx - sine * dy))
            ys.append(float(y + sine * dx + cosine * dy))
            zs.append(float(ground_z + dz))
        xs.append(None)
        ys.append(None)
        zs.append(None)
    return _trace("机器人模型", "lines", xs, ys, zs, line=dict(color="#f1f5f9", width=4))


def _transform_mesh_trace(name, local_mesh, pose, ground_z, color, opacity=0.98, showlegend=True):
    verts, tris = local_mesh
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
    world = verts @ rot.T + np.array([x, y, float(ground_z)], dtype=np.float32)
    trace = _mesh_trace(
        name,
        world[:, 0].tolist(), world[:, 1].tolist(), world[:, 2].tolist(),
        tris[:, 0].tolist(), tris[:, 1].tolist(), tris[:, 2].tolist(),
        color=color, opacity=opacity,
    )
    trace["showlegend"] = showlegend
    return trace


def _robot_solid(pose, ground_z, robot_meshes=None):
    """Real URDF 3D mesh (when available) or solid 3D fallback chassis resting on ground_z."""
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    traces = []
    if robot_meshes is not None and (robot_meshes[0] is not None or robot_meshes[1] is not None):
        body_mesh, wheel_mesh = robot_meshes
        if body_mesh is not None:
            traces.append(_transform_mesh_trace("机器人模型", body_mesh, pose, ground_z, "#e2e8f0", 0.98, True))
        if wheel_mesh is not None:
            traces.append(_transform_mesh_trace(
                "机器人轮组", wheel_mesh, pose, ground_z, "#334155", 0.98,
                showlegend=(body_mesh is None),
            ))
        return traces
    vx, vy, vz = [], [], []
    for dx, dy, dz in _BOX:
        vx.append(float(x + c * dx - s * dy))
        vy.append(float(y + s * dx + c * dy))
        vz.append(float(ground_z + dz))
    ti = [t[0] for t in _BOX_TRIS]
    tj = [t[1] for t in _BOX_TRIS]
    tk = [t[2] for t in _BOX_TRIS]
    body = _mesh_trace("机器人模型", vx, vy, vz, ti, tj, tk, color="#e2e8f0", opacity=0.98)
    arrow = [(0.0, 0.0, 0.82), (0.95, 0.0, 0.82), (0.72, 0.14, 0.82),
             (0.95, 0.0, 0.82), (0.72, -0.14, 0.82)]
    ax = [float(x + c * dx - s * dy) for dx, dy, _ in arrow]
    ay = [float(y + s * dx + c * dy) for dx, dy, _ in arrow]
    az = [float(ground_z + dz) for _, _, dz in arrow]
    heading = _trace("车头朝向", "lines", ax, ay, az,
                     line=dict(color="#38bdf8", width=6), showlegend=False)
    return [body, heading]


def _ring(name, pose, radius, height, color, width=2.5, segments=48):
    x, y = float(pose[0]), float(pose[1])
    angles = np.linspace(0.0, math.tau, segments + 1)
    xs = (x + float(radius) * np.cos(angles)).tolist()
    ys = (y + float(radius) * np.sin(angles)).tolist()
    return _trace(name, "lines", xs, ys, [float(height)] * len(xs),
                  line=dict(color=color, width=width))


def _merge_mask_rects(mask):
    """Merge a 2D boolean mask into maximal axis-aligned rectangles (r0, r1, c0, c1)."""
    h, w = mask.shape
    rects = []
    active = {}  # (c0, c1) -> r0
    for r in range(h):
        row = mask[r]
        runs = set()
        c = 0
        while c < w:
            if not row[c]:
                c += 1
                continue
            c0 = c
            while c < w and row[c]:
                c += 1
            runs.add((c0, c))
        for span in list(active):
            if span not in runs:
                rects.append((active.pop(span), r, span[0], span[1]))
        for span in runs:
            if span not in active:
                active[span] = r
    for span, r0 in active.items():
        rects.append((r0, h, span[0], span[1]))
    return rects


def _build_floor_mesh(mask, x0, y0, cell_m, z_floor):
    """Build a single batched Mesh3d trace for solid floor rectangles."""
    rects = _merge_mask_rects(mask)
    if not rects:
        return None
    vx, vy, vz, ti, tj, tk = [], [], [], [], [], []
    zf = float(z_floor)
    for r0, r1, c0, c1 in rects:
        base = len(vx)
        xa, xb = float(x0 + c0 * cell_m), float(x0 + c1 * cell_m)
        ya, yb = float(y0 + r0 * cell_m), float(y0 + r1 * cell_m)
        vx.extend((xa, xb, xb, xa))
        vy.extend((ya, ya, yb, yb))
        vz.extend((zf, zf, zf, zf))
        ti.extend((base, base))
        tj.extend((base + 1, base + 2))
        tk.extend((base + 2, base + 3))
    return _mesh_trace("地面", vx, vy, vz, ti, tj, tk,
                       color="#cbd5e1", opacity=0.92, lighting=_FLOOR_LIGHTING)


def _build_boxes_mesh(name, mask, x0, y0, cell_m, z_base, height_grid, default_h,
                      color, opacity=0.95, max_boxes=1200):
    """Extrude merged 2D obstacle rectangles into solid 3D walls/blocks."""
    cur_mask = mask
    cur_h = height_grid
    cur_cell = float(cell_m)
    rects = _merge_mask_rects(cur_mask)
    while len(rects) > max_boxes and cur_mask.shape[0] >= 4 and cur_mask.shape[1] >= 4:
        hh, ww = cur_mask.shape[0] // 2, cur_mask.shape[1] // 2
        cur_mask = cur_mask[:hh * 2, :ww * 2].reshape(hh, 2, ww, 2).any(axis=(1, 3))
        if cur_h is not None:
            cur_h = cur_h[:hh * 2, :ww * 2].reshape(hh, 2, ww, 2).max(axis=(1, 3))
        cur_cell *= 2.0
        rects = _merge_mask_rects(cur_mask)
    if not rects:
        return None
    vx, vy, vz, ti, tj, tk = [], [], [], [], [], []
    zb = float(z_base)
    for r0, r1, c0, c1 in rects[:max_boxes]:
        base = len(vx)
        xa, xb = float(x0 + c0 * cur_cell), float(x0 + c1 * cur_cell)
        ya, yb = float(y0 + r0 * cur_cell), float(y0 + r1 * cur_cell)
        if cur_h is not None:
            h_val = float(cur_h[r0:r1, c0:c1].max())
            h_top = max(0.35, min(2.20, h_val if h_val > 0.05 else default_h))
        else:
            h_top = float(default_h)
        zt = zb + h_top
        vx.extend((xa, xb, xb, xa, xa, xb, xb, xa))
        vy.extend((ya, ya, yb, yb, ya, ya, yb, yb))
        vz.extend((zb, zb, zb, zb, zt, zt, zt, zt))
        for a, b, c in _BOX_TRIS:
            ti.append(base + a)
            tj.append(base + b)
            tk.append(base + c)
    return _mesh_trace(name, vx, vy, vz, ti, tj, tk, color=color, opacity=opacity)


def _crop_xy(cloud, cx, cy, radius):
    if not len(cloud):
        return cloud
    near = ((cloud[:, 0] >= cx - radius) & (cloud[:, 0] <= cx + radius)
            & (cloud[:, 1] >= cy - radius) & (cloud[:, 1] <= cy + radius)
            & np.isfinite(cloud).all(axis=1))
    return cloud[near]


def _solid_scene_traces(static, live, cx, cy, radius, ground_z,
                        ground_clearance_m, ceiling_clearance_m,
                        occ_grid=None, floor_grid=None):
    """Build solid floor, solid extruded walls, and solid live obstacles."""
    traces = []
    cell_m = max(0.20, round((2.0 * radius) / 140.0, 2))
    x0, y0 = float(cx - radius), float(cy - radius)
    n = max(8, int(math.ceil((2.0 * radius) / cell_m)))
    floor_mask = np.zeros((n, n), dtype=bool)
    wall_mask = np.zeros((n, n), dtype=bool)
    wall_h = np.zeros((n, n), dtype=np.float32)

    def _project_grid_into(grid_tuple, target_floor, target_wall, is_pgm=False):
        if grid_tuple is None:
            return
        data, gx, gy, gres = grid_tuple[:4]
        if data is None or data.ndim != 2 or gres <= 0:
            return
        gh, gw = data.shape
        xs = x0 + (np.arange(n) + 0.5) * cell_m
        ys = y0 + (np.arange(n) + 0.5) * cell_m
        ix = np.floor((xs - float(gx)) / float(gres)).astype(np.int64)
        iy = np.floor((ys - float(gy)) / float(gres)).astype(np.int64)
        ok = ((iy >= 0) & (iy < gh))[:, None] & ((ix >= 0) & (ix < gw))[None, :]
        samp = data[np.ix_(np.clip(iy, 0, gh - 1), np.clip(ix, 0, gw - 1))]
        if is_pgm:
            if target_floor is not None:
                target_floor |= ok & (samp >= 250)
            if target_wall is not None:
                target_wall |= ok & (samp == 0)
        else:
            if target_floor is not None:
                target_floor |= ok & (samp == 0)
            if target_wall is not None:
                target_wall |= ok & (samp == 100)

    if occ_grid is not None:
        is_pgm = getattr(occ_grid[0], "dtype", None) == np.uint8
        _project_grid_into(occ_grid, floor_mask, wall_mask, is_pgm=is_pgm)
    if floor_grid is not None:
        _project_grid_into(floor_grid, floor_mask, None, is_pgm=False)

    static_near = _crop_xy(static, cx, cy, radius)
    if len(static_near):
        z_min = float(ground_z) + float(ground_clearance_m)
        z_max = float(ground_z) + float(ceiling_clearance_m)
        ix = np.floor((static_near[:, 0] - x0) / cell_m).astype(np.int64)
        iy = np.floor((static_near[:, 1] - y0) / cell_m).astype(np.int64)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        ix, iy, zs = ix[ok], iy[ok], static_near[ok, 2]
        g_mask = zs <= z_min
        if g_mask.any():
            floor_mask[iy[g_mask], ix[g_mask]] = True
        o_mask = (zs > z_min) & (zs <= z_max)
        if o_mask.any():
            oy, ox, oh = iy[o_mask], ix[o_mask], (zs[o_mask] - float(ground_z)).astype(np.float32)
            wall_mask[oy, ox] = True
            np.maximum.at(wall_h, (oy, ox), oh)

    # Ensure there is always a clean floor beneath walls when only wall points exist.
    if not floor_mask.any() and wall_mask.any():
        ys_w, xs_w = np.nonzero(wall_mask)
        floor_mask[ys_w.min():ys_w.max() + 1, xs_w.min():xs_w.max() + 1] = True

    floor_trace = _build_floor_mesh(floor_mask, x0, y0, cell_m, ground_z)
    if floor_trace is not None:
        traces.append(floor_trace)

    wall_trace = _build_boxes_mesh(
        "墙壁/障碍物", wall_mask, x0, y0, cell_m, ground_z,
        wall_h if wall_h.any() else None, default_h=1.60,
        color="#7c8aa5", opacity=0.95,
    )
    if wall_trace is not None:
        traces.append(wall_trace)

    live_near = _crop_xy(live, cx, cy, radius)
    if len(live_near):
        z_min = float(ground_z) + float(ground_clearance_m)
        z_max = float(ground_z) + float(ceiling_clearance_m)
        o_mask = (live_near[:, 2] > z_min) & (live_near[:, 2] <= z_max)
        pts = live_near[o_mask]
        if len(pts):
            l_cell = max(0.15, cell_m)
            ln = max(8, int(math.ceil((2.0 * radius) / l_cell)))
            lx = np.floor((pts[:, 0] - x0) / l_cell).astype(np.int64)
            ly = np.floor((pts[:, 1] - y0) / l_cell).astype(np.int64)
            lok = (lx >= 0) & (lx < ln) & (ly >= 0) & (ly < ln)
            live_mask = np.zeros((ln, ln), dtype=bool)
            live_h = np.zeros((ln, ln), dtype=np.float32)
            live_mask[ly[lok], lx[lok]] = True
            np.maximum.at(live_h, (ly[lok], lx[lok]),
                          (pts[lok, 2] - float(ground_z)).astype(np.float32))
            live_trace = _build_boxes_mesh(
                "实时障碍", live_mask, x0, y0, l_cell, ground_z,
                live_h, default_h=1.10, color="#22d3ee", opacity=0.90, max_boxes=400,
            )
            if live_trace is not None:
                traces.append(live_trace)
    return traces


def _points_scene_traces(static, live, cx, cy, radius, ground_z,
                         ground_clearance_m, ceiling_clearance_m):
    """Raw 3-band collision-height point cloud + live cyan scan."""
    traces = []
    static_ds = downsample_xyz(_crop_xy(static, cx, cy, radius), 4000)
    if len(static_ds):
        z_min = float(ground_z) + float(ground_clearance_m)
        z_max = float(ground_z) + float(ceiling_clearance_m)
        z_vals = static_ds[:, 2]
        bands = (
            (f"地面层 (<+{ground_clearance_m:.2f}m)", z_vals <= z_min,
             dict(color="#94a3b8", opacity=0.50, size=1.8)),
            (f"防撞障碍 (+{ground_clearance_m:.2f}~{ceiling_clearance_m:.2f}m)",
             (z_vals > z_min) & (z_vals <= z_max),
             dict(color="#c084fc", opacity=0.85, size=2.2)),
            (f"高空结构 (>+{ceiling_clearance_m:.2f}m)", z_vals > z_max,
             dict(color="#64748b", opacity=0.38, size=1.6)),
        )
        for name, mask, marker in bands:
            band_xyz = static_ds[mask]
            if len(band_xyz):
                x, y, z = band_xyz.T.tolist()
                traces.append(_trace(name, "markers", x, y, z, marker=marker))

    live_ds = downsample_xyz(_crop_xy(live, cx, cy, radius), 1500)
    if len(live_ds):
        x, y, z = live_ds.T.tolist()
        traces.append(_trace("实时激光点云", "markers", x, y, z,
                             marker=dict(color="#22d3ee", size=2.6)))
    return traces


def build_3d_figure(static_xyz=None, live_xyz=None, pose=None, ground_z=-0.92,
                    global_path=None, local_path=None, trail=None, goal=None,
                    view_range_m=30.0, missed_xy=None,
                    lidar_range_m=15.0, blind_range_m=0.5,
                    ground_clearance_m=0.06, ceiling_clearance_m=1.60,
                    render_mode="solid", occ_grid=None, floor_grid=None,
                    robot_meshes=None, chase_camera=True) -> dict:
    """Build a 3D Plotly figure in solid architectural mode or raw point-cloud mode."""
    static = _rows(static_xyz, 3, np.float32)
    live = _rows(live_xyz, 3, np.float32)
    if pose is not None and np.isfinite(pose).all():
        center = (float(pose[0]), float(pose[1]))
    else:
        pose = None
        reference = static[np.isfinite(static).all(axis=1)]
        if not len(reference):
            reference = live[np.isfinite(live).all(axis=1)]
        if len(reference):
            mean_xy = reference[:, :2].mean(axis=0, dtype=np.float64)
            center = (float(mean_xy[0]), float(mean_xy[1]))
        elif occ_grid is not None and occ_grid[0] is not None:
            data, gx, gy, gres = occ_grid[:4]
            center = (float(gx) + data.shape[1] * float(gres) * 0.5,
                      float(gy) + data.shape[0] * float(gres) * 0.5)
        else:
            center = (0.0, 0.0)

    radius = float(view_range_m) / 2.0
    cx, cy = center
    if render_mode == "points":
        traces = _points_scene_traces(static, live, cx, cy, radius, ground_z,
                                      ground_clearance_m, ceiling_clearance_m)
    else:
        traces = _solid_scene_traces(static, live, cx, cy, radius, ground_z,
                                     ground_clearance_m, ceiling_clearance_m,
                                     occ_grid=occ_grid, floor_grid=floor_grid)

    for name, points, offset, color, width in (
        ("全局路径", global_path, 0.08, "#38bdf8", 5),
        ("局部轨迹", local_path, 0.12, "#4ade80", 5),
        ("历史轨迹", trail, 0.05, "#94a3b8", 3),
    ):
        trace = _line(name, points, ground_z + offset, color, width)
        if trace is not None:
            traces.append(trace)
    if pose is not None:
        if render_mode == "points":
            traces.append(_robot_wireframe(pose, ground_z))
        else:
            traces.extend(_robot_solid(pose, ground_z, robot_meshes=robot_meshes))
        if lidar_range_m and lidar_range_m > 0:
            traces.append(_ring(f"雷达有效范围({lidar_range_m:g}m)", pose,
                                lidar_range_m, ground_z + 0.06, "#e040fb", width=2.5))
        if blind_range_m and blind_range_m > 0:
            traces.append(_ring(f"近场盲区({blind_range_m:g}m)", pose,
                                blind_range_m, ground_z + 0.06, "#fb923c", width=2.5))
    missed = _rows(missed_xy, 2, np.float32)
    missed = missed[np.isfinite(missed).all(axis=1)]
    if len(missed):
        near_m = ((missed[:, 0] >= cx - radius) & (missed[:, 0] <= cx + radius)
                  & (missed[:, 1] >= cy - radius) & (missed[:, 1] <= cy + radius))
        mpts = missed[near_m]
        if len(mpts) > 500:
            mpts = mpts[np.linspace(0, len(mpts), 500, endpoint=False, dtype=np.intp)]
        if len(mpts):
            mx, my = mpts.T.tolist()
            traces.append(_trace("漏检/盲区", "markers", mx, my,
                                 [float(ground_z + 0.05)] * len(mx),
                                 marker=dict(color="#f97316", size=3.4, opacity=0.85)))
    if goal is not None and np.isfinite(goal[:2]).all():
        x, y = map(float, goal[:2])
        traces.append(_trace("导航目标", "markers", [x], [y], [ground_z + 0.35],
                             marker=dict(color="#fbbf24", symbol="diamond", size=6)))

    hidden_axis = dict(
        visible=False, showgrid=False, showbackground=False,
        zeroline=False, showticklabels=False, title="",
    )
    scene = dict(
        xaxis=dict(hidden_axis),
        yaxis=dict(hidden_axis),
        zaxis=dict(hidden_axis),
        bgcolor=_BACKGROUND,
    )
    if chase_camera and pose is not None:
        rx, ry, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        min_half = (float(lidar_range_m) + 1.5) if (lidar_range_m and lidar_range_m > 0) else 8.0
        half_xy = max(min_half, min(18.0, radius))
        z_lo, z_hi = float(ground_z) - 0.15, float(ground_z) + 3.20
        scene["xaxis"]["range"] = [rx - half_xy, rx + half_xy]
        scene["yaxis"]["range"] = [ry - half_xy, ry + half_xy]
        scene["zaxis"]["range"] = [z_lo, z_hi]
        scene["aspectmode"] = "manual"
        scene["aspectratio"] = dict(x=1.0, y=1.0, z=round((z_hi - z_lo) / (2.0 * half_xy), 4))
        c, s = math.cos(yaw), math.sin(yaw)
        scene["camera"] = dict(
            up=dict(x=0.0, y=0.0, z=1.0),
            center=dict(x=round(0.14 * c, 4), y=round(0.14 * s, 4), z=-0.36),
            eye=dict(x=round(-0.50 * c, 4), y=round(-0.50 * s, 4), z=0.22),
        )
        scene["uirevision"] = f"chase-{round(rx, 1)}-{round(ry, 1)}-{round(yaw, 1)}"
    else:
        scene["aspectmode"] = "data"
        scene["uirevision"] = _CAMERA_REVISION

    fig = dict(data=traces, layout=dict(
        paper_bgcolor=_BACKGROUND, plot_bgcolor=_BACKGROUND,
        uirevision=_CAMERA_REVISION, font=dict(color="#cbd5e1"),
        margin=dict(l=0, r=0, t=0, b=0),
        legend=dict(orientation="h", y=0, bgcolor="rgba(11,17,32,0.75)"),
        scene=scene,
    ), config=dict(responsive=True, displaylogo=False))
    # Explicit datarevision forces Plotly.react to cleanly rebuild WebGL buffers
    # whenever traces are added, removed, or updated (prevents stale rings/freezes).
    fig["layout"]["datarevision"] = str(hash((compute_3d_visual_key(fig), scene.get("uirevision"))))
    return fig


def compute_3d_visual_key(figure):
    """Fingerprint visible coordinates and trace identities for frame deduplication."""
    return tuple((
        trace["uid"],
        trace.get("type", "scatter3d"),
        hash((tuple(trace["x"]), tuple(trace["y"]), tuple(trace["z"]),
              tuple(trace.get("i", ())))),
    ) for trace in figure["data"])
