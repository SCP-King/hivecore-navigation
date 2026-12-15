"""Pure, testable geometry and data contracts for the N-01 live stack."""
import math
from bisect import bisect_left
import numpy as np

try:
    from scipy.ndimage import label as _ndimage_label
except ImportError:  # ROS deployments declare scipy, but keep core importable without it.
    _ndimage_label = None


_VOXEL_BITS = 21
_VOXEL_BIAS = 1 << (_VOXEL_BITS - 1)


def packed_voxel_keys(points, voxel_size):
    """Pack signed XYZ voxel coordinates losslessly into an int64 array."""
    pts = np.asarray(points)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError("voxel_points_must_be_n_by_3")
    voxel = float(voxel_size)
    if not math.isfinite(voxel) or voxel <= 0.0:
        raise ValueError("invalid_voxel_size")
    cells = np.floor(pts / voxel).astype(np.int64)
    if cells.size and (cells.min() < -_VOXEL_BIAS or cells.max() >= _VOXEL_BIAS):
        raise OverflowError("voxel_coordinate_exceeds_signed_21_bit_range")
    unsigned = cells + _VOXEL_BIAS
    return ((unsigned[:, 0] << (2 * _VOXEL_BITS))
            | (unsigned[:, 1] << _VOXEL_BITS)
            | unsigned[:, 2]).astype(np.int64, copy=False)


def unmatched_static_voxel_mask(points, voxel_size, sorted_static_keys):
    """Find non-static points via binary search over sorted packed keys."""
    keys = packed_voxel_keys(points, voxel_size)
    static = np.asarray(sorted_static_keys, dtype=np.int64)
    if not static.size:
        return np.ones(keys.shape, dtype=np.bool_)
    positions = np.searchsorted(static, keys)
    matched = positions < static.size
    matched[matched] = static[positions[matched]] == keys[matched]
    return ~matched


def localization_is_tracking(status):
    """Validate only fields actually represented by the external LocStatus."""
    if isinstance(status, dict) and status.get('readiness_semantics') == 'mapping_session_and_fresh_pose':
        if str(status.get('status_mapping_valid', '')).lower() != 'true':
            return False, 'mapping_status_contract_mismatch'
        if str(status.get('session', '')).lower() != 'mapping':
            return False, 'mapping_not_active'
        if str(status.get('mapping_pose_available', status.get('mapping_pose_fresh', ''))).lower() != 'true':
            return False, 'mapping_pose_not_available'
        return True, 'mapping_ready'
    required = ("map_loaded", "session", "reloc_ok", "reloc_fitness")
    if not isinstance(status, dict) or any(key not in status for key in required):
        return False, "localization_status_contract_mismatch"
    if str(status["map_loaded"]).lower() != "true":
        return False, "localization_map_not_loaded"
    if str(status["session"]).lower() != "tracking":
        return False, "localization_not_tracking"
    if str(status["reloc_ok"]).lower() != "true":
        return False, "localization_relocalization_not_ok"
    try:
        fitness = float(status["reloc_fitness"])
    except (TypeError, ValueError, OverflowError):
        return False, "localization_reloc_fitness_invalid"
    if not math.isfinite(fitness) or fitness < 0.0:
        return False, "localization_reloc_fitness_invalid"
    return True, "tracking_ready"


def mapping_navigation_status(session, source_stamp_ns, now_ns, pose_stamp_ns,
                              pose_receive_age_s, max_pose_age_s=0.7):
    """Mapping has no map-loaded, relocation or ICP-quality claims.

    This only reports an active session and a recent normalized SLAM pose;
    downstream scan, odometry, held-pose and execution checks remain mandatory.
    """
    pose_age = (now_ns - pose_stamp_ns) / 1e9 if pose_stamp_ns > 0 else float('inf')
    valid = (source_stamp_ns > 0 and -0.2 <= (now_ns-source_stamp_ns)/1e9 <= 1.0
             and isinstance(session, str) and session in ('idle', 'mapping'))
    fresh = (pose_stamp_ns > 0 and -0.2 <= pose_age <= max_pose_age_s
             and 0 <= pose_receive_age_s <= max_pose_age_s)
    # Session readiness must not veto the bridge's measured-odometry prediction
    # at 0.7s. The bridge independently enforces 5s / 0.12m / 0.20rad budgets,
    # original timestamps, held-pose rejection, scan age and odometry continuity.
    available = (pose_stamp_ns > 0 and -0.2 <= pose_age <= 5.0
                 and 0 <= pose_receive_age_s <= 5.0)
    return dict(session=session, readiness_semantics='mapping_session_and_fresh_pose',
                status_mapping_valid=str(valid).lower(),
                source_stamp_valid=str(source_stamp_ns > 0).lower(),
                mapping_pose_fresh=str(fresh).lower(),
                mapping_pose_available=str(available).lower(),
                mapping_pose_age_s=str(pose_age),
                mapping_pose_stamp_ns=str(pose_stamp_ns))


def select_latest_tf_stamp(requested_stamp_ns, tf_stamp_ns, max_lag_s):
    """Resolve a live pose to the actual latest TF sample without falsifying time.

    A zero TF stamp denotes a static transform and is valid at the requested
    odometry time. Dynamic TF may trail odometry by a bounded amount; callers
    must use odometry interpolated at the returned TF timestamp.
    """
    try:
        requested = int(requested_stamp_ns)
        transform = int(tf_stamp_ns)
        max_lag = float(max_lag_s)
    except (TypeError, ValueError, OverflowError):
        return None
    if (
        requested <= 0 or transform < 0
        or not math.isfinite(max_lag) or max_lag < 0.0
    ):
        return None
    if transform == 0:
        return requested
    if transform > requested:
        return None
    lag_s = (requested - transform) / 1e9
    if lag_s > max_lag:
        return None
    return transform


def select_pose_anchor(samples, stamp_ns, max_delta_s):
    """Select a nearby SLAM anchor; prefer a causal previous sample."""
    if not samples:
        return None
    try:
        target = int(stamp_ns)
        max_delta = float(max_delta_s)
    except (TypeError, ValueError, OverflowError):
        return None
    if target <= 0 or not math.isfinite(max_delta) or max_delta < 0.0:
        return None
    stamps = [int(sample[0]) for sample in samples]
    index = bisect_left(stamps, target)
    if index < len(samples) and stamps[index] == target:
        return samples[index]
    if index > 0:
        previous = samples[index - 1]
        if 0 <= (target - int(previous[0])) / 1e9 <= max_delta:
            return previous
    if index < len(samples):
        following = samples[index]
        if 0 <= (int(following[0]) - target) / 1e9 <= max_delta:
            return following
    return None

def rotate_translate(point, translation, quaternion):
    """Apply a normalized xyzw rigid transform to one XYZ point."""
    x, y, z = (float(v) for v in point)
    tx, ty, tz = (float(v) for v in translation)
    qx, qy, qz, qw = (float(v) for v in quaternion)
    qn = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if not math.isfinite(qn) or qn < 1e-9:
        raise ValueError("invalid_transform_quaternion")
    qx, qy, qz, qw = qx/qn, qy/qn, qz/qn, qw/qn
    ix = qw*x + qy*z - qz*y
    iy = qw*y + qz*x - qx*z
    iz = qw*z + qx*y - qy*x
    iw = -qx*x - qy*y - qz*z
    rx = ix*qw + iw*(-qx) + iy*(-qz) - iz*(-qy)
    ry = iy*qw + iw*(-qy) + iz*(-qx) - ix*(-qz)
    rz = iz*qw + iw*(-qz) + ix*(-qy) - iy*(-qx)
    out = (rx+tx, ry+ty, rz+tz)
    if not all(math.isfinite(v) for v in out):
        raise ValueError("nonfinite_transformed_point")
    return out


def decode_pointcloud_xyz(msg, max_points=100000, max_range_m=None, *, exclude_ground=False):
    """Decode x/y/z FLOAT32 or FLOAT64 fields, honoring offsets, endian and row padding."""
    width, height = int(msg.width), int(msg.height)
    point_step, row_step = int(msg.point_step), int(msg.row_step)
    total = width * height
    if width <= 0 or height <= 0 or point_step <= 0 or total <= 0:
        raise ValueError("cloud_empty_or_invalid_dimensions")
    if total > int(max_points):
        raise ValueError("cloud_point_count_out_of_bounds")
    if row_step < width * point_step:
        raise ValueError("cloud_row_step_invalid")
    data = memoryview(msg.data)
    if len(data) < row_step * height:
        raise ValueError("cloud_data_layout_invalid")

    fields = {str(f.name): f for f in msg.fields}
    names, formats, offsets = [], [], []
    endian = ">" if bool(msg.is_bigendian) else "<"
    coordinate_fields = ("x", "y", "z")
    if exclude_ground and "ground" in fields:
        coordinate_fields += ("ground",)
    for name in coordinate_fields:
        if name not in fields:
            raise ValueError("cloud_missing_xyz")
        field = fields[name]
        datatype = int(field.datatype)
        if int(field.count) != 1 or datatype not in (7, 8):
            raise ValueError("cloud_xyz_must_be_float")
        size = 4 if datatype == 7 else 8
        offset = int(field.offset)
        if offset < 0 or offset + size > point_step:
            raise ValueError("cloud_xyz_offset_out_of_record")
        names.append(name)
        formats.append(np.dtype(endian + ("f4" if size == 4 else "f8")))
        offsets.append(offset)

    dtype = np.dtype({
        "names": names,
        "formats": formats,
        "offsets": offsets,
        "itemsize": point_step,
    })
    try:
        records = np.ndarray(
            shape=(height, width),
            dtype=dtype,
            buffer=data,
            strides=(row_step, point_step),
        )
    except (TypeError, ValueError, BufferError) as exc:
        raise ValueError("cloud_record_layout_invalid") from exc

    points = np.column_stack((
        records["x"].reshape(-1),
        records["y"].reshape(-1),
        records["z"].reshape(-1),
    ))
    mask = np.isfinite(points).all(axis=1)
    if "ground" in records.dtype.names:
        mask &= ~(records["ground"].reshape(-1) > .5)
    if max_range_m is not None:
        max_range = float(max_range_m)
        if not math.isfinite(max_range) or max_range <= 0:
            raise ValueError("invalid_max_range")
        mask &= np.einsum("ij,ij->i", points, points) <= max_range * max_range
    points = np.asarray(points[mask], dtype=np.float32)
    if points.shape[0] == 0:
        raise ValueError("cloud_has_no_usable_points")
    return np.ascontiguousarray(points)


def transform_points(points, translation, quaternion):
    """Vectorized rigid transform for an N x 3 float array."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3 or not np.isfinite(pts).all():
        raise ValueError("invalid_xyz_array")
    t = np.asarray(translation, dtype=np.float64)
    q = np.asarray(quaternion, dtype=np.float64)
    if t.shape != (3,) or q.shape != (4,) or not np.isfinite(t).all():
        raise ValueError("invalid_transform")
    qn = float(np.linalg.norm(q))
    if not math.isfinite(qn) or qn < 1e-9:
        raise ValueError("invalid_transform_quaternion")
    q = q / qn
    qv, qw = q[:3], q[3]
    uv = np.cross(qv, pts)
    uuv = np.cross(qv, uv)
    out = pts + 2.0 * (qw * uv + uuv) + t
    if not np.isfinite(out).all():
        raise ValueError("nonfinite_transformed_points")
    return np.ascontiguousarray(out, dtype=np.float32)


def estimate_velocity(previous, current, max_speed=3.0):
    """Finite-difference map-frame velocity; zero and invalid on bad dt."""
    if previous is None:
        return (0.0, 0.0, 0.0), False
    p_xyz, p_stamp = previous
    c_xyz, c_stamp = current
    dt = float(c_stamp) - float(p_stamp)
    if not math.isfinite(dt) or dt < 0.02 or dt > 0.5:
        return (0.0, 0.0, 0.0), False
    vel = tuple((float(c_xyz[i])-float(p_xyz[i]))/dt for i in range(3))
    speed = math.sqrt(sum(v*v for v in vel))
    if not all(math.isfinite(v) for v in vel) or speed > max_speed:
        return (0.0, 0.0, 0.0), False
    return vel, True



def normalize_quaternion(quaternion):
    """Return a finite unit quaternion in xyzw order."""
    q = np.asarray(quaternion, dtype=np.float64)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError("invalid_quaternion")
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("invalid_quaternion_norm")
    return tuple(float(v) for v in (q / norm))


def pose_samples_equivalent(existing, position, orientation,
                            position_tolerance_m=0.02,
                            orientation_tolerance_rad=0.035):
    """Compare same-stamp pose samples, treating q and -q as equivalent."""
    try:
        old_position = np.asarray(existing[1], dtype=np.float64)
        new_position = np.asarray(position, dtype=np.float64)
        old_orientation = np.asarray(
            normalize_quaternion(existing[2]), dtype=np.float64)
        new_orientation = np.asarray(
            normalize_quaternion(orientation), dtype=np.float64)
        position_tolerance = float(position_tolerance_m)
        orientation_tolerance = float(orientation_tolerance_rad)
    except (IndexError, TypeError, ValueError, OverflowError):
        return False
    if (
        old_position.shape != (3,) or new_position.shape != (3,)
        or not np.isfinite(old_position).all()
        or not np.isfinite(new_position).all()
        or not math.isfinite(position_tolerance) or position_tolerance < 0.0
        or not math.isfinite(orientation_tolerance) or orientation_tolerance < 0.0
    ):
        return False
    position_delta = float(np.linalg.norm(old_position - new_position))
    dot = abs(float(np.dot(old_orientation, new_orientation)))
    orientation_delta = 2.0 * math.acos(min(1.0, max(-1.0, dot)))
    return bool(
        position_delta <= position_tolerance
        and orientation_delta <= orientation_tolerance
    )


def quaternion_multiply(a, b):
    """Compose rotations a * b in xyzw order."""
    ax, ay, az, aw = normalize_quaternion(a)
    bx, by, bz, bw = normalize_quaternion(b)
    return normalize_quaternion((
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz,
    ))


def quaternion_slerp(a, b, fraction):
    """Shortest-arc spherical interpolation between xyzw quaternions."""
    q0 = np.asarray(normalize_quaternion(a), dtype=np.float64)
    q1 = np.asarray(normalize_quaternion(b), dtype=np.float64)
    u = float(fraction)
    if not math.isfinite(u) or u < 0.0 or u > 1.0:
        raise ValueError("quaternion_interpolation_fraction_out_of_range")
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        return normalize_quaternion(q0 + u * (q1 - q0))
    theta = math.acos(dot)
    sin_theta = math.sin(theta)
    if abs(sin_theta) < 1e-9:
        return normalize_quaternion(q0)
    return normalize_quaternion(
        (math.sin((1.0-u)*theta) / sin_theta) * q0
        + (math.sin(u*theta) / sin_theta) * q1
    )


def compose_transform(parent_from_mid_translation, parent_from_mid_quaternion,
                      mid_from_child_translation, mid_from_child_quaternion):
    """Compose parent<-mid and mid<-child into parent<-child."""
    t1 = tuple(float(v) for v in parent_from_mid_translation)
    t2 = tuple(float(v) for v in mid_from_child_translation)
    if len(t1) != 3 or len(t2) != 3 or not all(
        math.isfinite(v) for v in t1 + t2
    ):
        raise ValueError("invalid_transform_translation")
    q1 = normalize_quaternion(parent_from_mid_quaternion)
    q2 = normalize_quaternion(mid_from_child_quaternion)
    translation = rotate_translate(t2, t1, q1)
    rotation = quaternion_multiply(q1, q2)
    return translation, rotation



def invert_transform(translation, quaternion):
    """Invert a parent<-child rigid transform (translation, xyzw quaternion)."""
    t = tuple(float(v) for v in translation)
    if len(t) != 3 or not all(math.isfinite(v) for v in t):
        raise ValueError("invalid_transform_translation")
    qx, qy, qz, qw = normalize_quaternion(quaternion)
    inverse_q = (-qx, -qy, -qz, qw)
    inverse_t = rotate_translate(tuple(-v for v in t), (0.0, 0.0, 0.0), inverse_q)
    return inverse_t, inverse_q


def motion_compensated_pose(map_anchor, odom_anchor, odom_target):
    """Propagate a map-frame body pose anchor using relative odometry motion.

    All three poses must describe the same rigid body frame. The odometry
    parent frame cancels in inv(odom_anchor) * odom_target, so no map<->odom
    alignment or absolute odometry origin is assumed.
    """
    map_t, map_q = map_anchor
    anchor_t, anchor_q = odom_anchor
    target_t, target_q = odom_target
    inverse_anchor = invert_transform(anchor_t, anchor_q)
    relative_motion = compose_transform(
        inverse_anchor[0], inverse_anchor[1], target_t, target_q)
    return compose_transform(map_t, map_q, relative_motion[0], relative_motion[1])

def interpolate_pose(samples, stamp_ns, max_gap_s=0.5):
    """Interpolate a stamped pose at a requested timestamp; never extrapolate.

    Each sample is (stamp_ns, xyz_tuple, quaternion_xyzw_tuple). A single exact
    timestamp is accepted; otherwise two bracketing samples are required.
    """
    target = int(stamp_ns)
    gap_limit = float(max_gap_s)
    if target <= 0 or not math.isfinite(gap_limit) or gap_limit <= 0.0:
        raise ValueError("invalid_pose_interpolation_request")
    ordered = sorted(samples, key=lambda sample: int(sample[0]))
    if not ordered:
        return None
    for sample_stamp, xyz, quaternion in ordered:
        if int(sample_stamp) == target:
            position = tuple(float(v) for v in xyz)
            if len(position) != 3 or not all(math.isfinite(v) for v in position):
                raise ValueError("invalid_pose_position")
            return position, normalize_quaternion(quaternion)
    for left, right in zip(ordered[:-1], ordered[1:]):
        t0, p0, q0 = left
        t1, p1, q1 = right
        t0, t1 = int(t0), int(t1)
        if t0 < target < t1:
            gap = (t1 - t0) / 1e9
            if gap <= 0.0 or gap > gap_limit:
                return None
            alpha = (target - t0) / float(t1 - t0)
            p0 = np.asarray(p0, dtype=np.float64)
            p1 = np.asarray(p1, dtype=np.float64)
            if p0.shape != (3,) or p1.shape != (3,) or not (
                np.isfinite(p0).all() and np.isfinite(p1).all()
            ):
                raise ValueError("invalid_pose_position")
            position = tuple(float(v) for v in (p0 + alpha * (p1 - p0)))
            orientation = quaternion_slerp(q0, q1, alpha)
            return position, orientation
    return None


def cluster_xy_points(points, cell_size=0.30, min_points=6, max_clusters=64):
    """Connected components over occupied XY cells; returns arrays of real points."""
    pts = np.asarray(points, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3 or pts.size == 0:
        return []
    cell = float(cell_size)
    if not math.isfinite(cell) or cell <= 0:
        raise ValueError("invalid_cluster_cell_size")
    keys = np.floor(pts[:, :2] / cell).astype(np.int64)
    origin = keys.min(axis=0)
    local = keys - origin
    shape = tuple((local.max(axis=0) + 1).tolist())
    occupancy = np.zeros(shape, dtype=np.bool_)
    occupancy[local[:, 0], local[:, 1]] = True
    connectivity = np.ones((3, 3), dtype=np.bool_)
    if _ndimage_label is not None:
        cell_labels, _ = _ndimage_label(occupancy, structure=connectivity)
    else:
        # Vectorized 8-neighbour label propagation fallback. The only Python
        # loop is over convergence rounds, never points/cells/components.
        cell_labels = np.arange(1, occupancy.size + 1, dtype=np.int64).reshape(shape)
        cell_labels[~occupancy] = 0
        sentinel = np.iinfo(np.int64).max
        while True:
            padded = np.pad(cell_labels, 1, constant_values=0)
            neighbours = np.stack([
                padded[1 + dx:1 + dx + shape[0], 1 + dy:1 + dy + shape[1]]
                for dx in (-1, 0, 1) for dy in (-1, 0, 1)
            ])
            candidate = np.min(np.where(neighbours > 0, neighbours, sentinel), axis=0)
            candidate[~occupancy] = 0
            if np.array_equal(candidate, cell_labels):
                break
            cell_labels = candidate
        occupied_labels = np.unique(cell_labels[occupancy])
        remap = np.zeros(int(occupied_labels[-1]) + 1, dtype=np.int64)
        remap[occupied_labels] = np.arange(1, occupied_labels.size + 1)
        cell_labels = remap[cell_labels]

    point_labels = cell_labels[local[:, 0], local[:, 1]].astype(np.int64, copy=False)
    component_count = int(point_labels.max(initial=0))
    sizes = np.bincount(point_labels, minlength=component_count + 1)

    # Compute all component statistics in NumPy. These arrays also make the
    # component ordering independent of scipy's bounding-box scan direction.
    sums = np.zeros((component_count + 1, 3), dtype=np.float64)
    np.add.at(sums, point_labels, pts)
    minimum = np.full((component_count + 1, 3), np.inf, dtype=np.float64)
    maximum = np.full((component_count + 1, 3), -np.inf, dtype=np.float64)
    np.minimum.at(minimum, point_labels, pts)
    np.maximum.at(maximum, point_labels, pts)
    centroids = sums[1:] / np.maximum(sizes[1:, None], 1)
    del minimum, maximum, centroids  # metadata is deliberately computed in C/NumPy

    first_index = np.full(component_count + 1, pts.shape[0], dtype=np.int64)
    np.minimum.at(first_index, point_labels, np.arange(pts.shape[0], dtype=np.int64))
    valid = np.flatnonzero(sizes >= int(min_points))
    valid = valid[valid != 0]
    valid = valid[np.argsort(first_index[valid], kind="stable")][:int(max_clusters)]
    # Preserve original point order within every deterministic component.
    return [pts[point_labels == label] for label in valid]


def four_wheel_steer_screen(path_xyz, max_speed=0.25, max_accel=0.25,
                            wheel_base_x=0.56, track_y=0.27,
                            wheel_radius=0.095, steering_limit=math.pi,
                            delta_y=0.085, initial_steering=None, body_yaw=None, geometry_override=None,
                            allow_retime=False, _retime_depth=0, runtime_limits=None):
    """Necessary-condition screen using native controller IK, never actuator output.

    Tangent-heading, vy=0 path timing remains a screening assumption. Native IK
    does not certify the URDF geometry, controller dynamics or collision envelope.
    """
    from .hive2_kinematics import controller_geometry, screen_sequence, contact_points, MODEL_ID
    pts = np.asarray(path_xyz, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3 or pts.shape[0] < 3:
        raise ValueError("path_requires_at_least_three_xyz_points")
    if not np.isfinite(pts).all():
        raise ValueError("path_contains_nonfinite_points")
    params = (max_speed, max_accel, wheel_base_x, track_y, wheel_radius, steering_limit)
    if not all(math.isfinite(float(v)) and float(v) > 0 for v in params):
        raise ValueError("invalid_wheel_screen_parameters")

    step = np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)
    keep = np.concatenate(([True], step > 1e-5))
    pts = pts[keep]
    if pts.shape[0] < 3:
        raise ValueError("path_has_insufficient_distinct_points")
    # B-spline tables are uniform in time: stopped endpoints contain micron
    # steps, whose tangent differences amplify into fictitious steering rates.
    # Screen at 2 cm arc spacing (below the 5 cm occupancy resolution), retaining
    # both endpoints. This remains a discrete necessary-condition check.
    raw_arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(pts[:,:2],axis=0),axis=1))]
    count=max(3,int(math.ceil(raw_arc[-1]/.02))+1)
    sample_arc=np.linspace(0.,raw_arc[-1],count)
    pts=np.column_stack([np.interp(sample_arc,raw_arc,pts[:,i]) for i in range(3)])
    ds = np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)
    arc = np.concatenate(([0.0], np.cumsum(ds)))
    segment_yaw = np.unwrap(np.arctan2(np.diff(pts[:, 1]), np.diff(pts[:, 0])))
    yaw = np.empty(pts.shape[0], dtype=np.float64)
    yaw[0], yaw[-1] = segment_yaw[0], segment_yaw[-1]
    if pts.shape[0] > 2:
        yaw[1:-1] = 0.5 * (segment_yaw[:-1] + segment_yaw[1:])
    if allow_retime and pts.shape[0] >= 10 and arc[-1] >= 0.30:
        # Real 4WS Pure Pursuit tracks with 0.50-0.85 m lookahead (wheelbase 0.56 m),
        # so evaluate curvature over a 0.32 m physical chord rather than raw 2 cm
        # finite differences that explode (~25 m^-1) on tiny B-spline start hooks.
        half_w = min(8, max(1, (pts.shape[0] - 1) // 4))
        idx = np.arange(pts.shape[0])
        lo = np.maximum(0, idx - half_w)
        hi = np.minimum(pts.shape[0] - 1, idx + half_w)
        # Estimate both tangents from chords. A single 2 cm endpoint heading
        # otherwise drops out of the window in one tick, inventing a steer-rate spike.
        span = max(1, half_w // 2)
        left, right = np.maximum(0, idx - span), np.minimum(len(idx) - 1, idx + span)
        chord = pts[right, :2] - pts[left, :2]
        heading = np.unwrap(np.arctan2(chord[:, 1], chord[:, 0]))
        center = (arc[left] + arc[right]) * .5
        curvature = (heading[hi] - heading[lo]) / np.maximum(center[hi] - center[lo], 1e-6)
    else:
        curvature = np.gradient(yaw, arc, edge_order=1)

    geometry = controller_geometry() if geometry_override is None else geometry_override
    screen_curvature = curvature
    speed_cap = np.full(len(pts), float(max_speed))
    if allow_retime and body_yaw is None:
        yaw_lim = min(0.45, geometry.max_angular_speed)
        # Match the controller and FourWsSmoothFilter Ackermann limit.
        max_k = 1.0 / (2.05 * (0.5 * geometry.wheel_base_y + geometry.delta_y))
        screen_curvature = np.clip(curvature, -max_k, max_k)
        kappa_abs = np.abs(screen_curvature)
        speed_cap = np.minimum(speed_cap, np.minimum(
            yaw_lim / np.maximum(kappa_abs, 1e-6),
            np.sqrt(0.18 / np.maximum(0.10, kappa_abs))))

    speed = np.zeros(pts.shape[0], dtype=np.float64)
    for i in range(1, len(speed)):
        speed[i] = min(speed_cap[i], math.sqrt(
            speed[i-1] * speed[i-1] + 2.0 * float(max_accel) * ds[i-1]))
    speed[-1] = 0.0
    for i in range(len(speed)-2, -1, -1):
        speed[i] = min(speed[i], math.sqrt(
            speed[i+1] * speed[i+1] + 2.0 * float(max_accel) * ds[i]))

    accel = np.abs(np.diff(speed * speed) / np.maximum(2.0 * ds, 1e-9))
    yaw_rate = speed * screen_curvature
    if not np.allclose((wheel_radius,wheel_base_x,track_y,delta_y),
                       (geometry.wheel_radius,geometry.wheel_base_x,geometry.wheel_base_y,geometry.delta_y),
                       rtol=0.,atol=1e-9):
        raise ValueError('navigation_geometry_mismatches_installed_chassis_controller')
    q = np.zeros(4) if initial_steering is None else np.asarray(initial_steering,dtype=float)
    if body_yaw is None:
        twists=np.column_stack((speed,np.zeros_like(speed),yaw_rate))
    else:
        if not math.isfinite(body_yaw):raise ValueError('invalid_body_yaw')
        relative=yaw-float(body_yaw)
        twists=np.column_stack((speed*np.cos(relative),speed*np.sin(relative),np.zeros_like(speed)))
        yaw_rate=np.zeros_like(speed)
    twists[(speed<geometry.spin_threshold)&(np.abs(yaw_rate)<.01)]=0.
    intervals=np.r_[1.,2.*ds/np.maximum(speed[:-1]+speed[1:],1e-9)]
    angles,wheel_rates,steer_rates=screen_sequence(twists,intervals,q,geometry)
    initial_alignment=float(np.max(np.abs(angles[1]-angles[0])))
    max_steer = float(np.max(np.abs(angles)))
    max_wheel_angular = float(np.max(np.abs(wheel_rates)))
    max_wheel_linear = max_wheel_angular*float(wheel_radius)
    # Initial wheel alignment is a separate stop-and-align phase; include its
    # required angle but do not invent its duration from a spatial-only path.
    max_steer_rate = float(np.max(np.abs(np.asarray(steer_rates)[2:]))) if len(speed)>2 else 0.
    max_path_accel = float(np.max(accel)) if accel.size else 0.0
    first_idx = next((i for i, v in enumerate(speed) if v >= 0.03), min(1, len(speed)-1))
    names = ('fl','fr','rl','rr')
    first_angles = dict(zip(names,map(float,angles[first_idx])))
    wheel_positions = dict(zip(names,contact_points(angles[first_idx],geometry)))
    checks = (
        ('steering_angle_limit', max_steer, float(steering_limit), 1e-6),
        ('wheel_speed_limit', max_wheel_angular, float((runtime_limits or {}).get('chassis.drive.max_speed',20.)), 1e-6),
        ('steering_rate_limit', max_steer_rate, float((runtime_limits or {}).get('chassis.steer.max_speed',1.57)), 1e-6),
        ('body_yaw_rate_limit', float(np.max(np.abs(yaw_rate))), min(.45,geometry.max_angular_speed) if allow_retime else geometry.max_angular_speed, 1e-6),
        ('path_speed_limit', float(np.max(speed)), float(max_speed), 1e-6),
        ('path_acceleration_limit', max_path_accel, float(max_accel), 1e-3),
    )
    failures = [dict(reason=reason, observed=value, limit=limit)
                for reason, value, limit, tolerance in checks if value > limit+tolerance]
    if allow_retime and failures and _retime_depth<4:
        rate_limits={'steering_rate_limit','wheel_speed_limit','body_yaw_rate_limit'}
        if all(f['reason'] in rate_limits for f in failures):
            factor=min(f['limit']/f['observed'] for f in failures)*.85
            slower=float(max_speed)*min(.85,factor)
            # Below this the native chassis may switch translation into spin.
            if slower>=max(.012,geometry.spin_threshold+.002):
                result=four_wheel_steer_screen(path_xyz,slower,max_accel,wheel_base_x,track_y,
                    wheel_radius,steering_limit,delta_y,initial_steering,body_yaw,geometry_override,
                    allow_retime=True,_retime_depth=_retime_depth+1,runtime_limits=runtime_limits)
                result['retiming_failures']=failures
                result['retiming_applied']=True
                result['requested_speed_mps']=float(max_speed)
                return result
    return {
        "retiming_applied": _retime_depth>0,
        "recommended_speed_mps": float(max_speed),
        "necessary_conditions_pass": not failures,
        "kinematic_failures": failures,
        "geometry_basis": "native_controller_contact_point_with_delta_y",
        "kinematics_model": MODEL_ID,
        "tracking_model": "fixed_heading_translation" if body_yaw is not None else "reduced_v_omega_curvature",
        "steering_limit_conflict": bool(steering_limit < geometry.controller_steering_limit),
        "controller_steering_limit_rad": geometry.controller_steering_limit,
        "physical_steering_screen_limit_rad": float(steering_limit),
        "initial_alignment_required_rad": initial_alignment,
        "max_abs_steering_rate_radps": max_steer_rate,
        "max_abs_yaw_rate_radps": float(np.max(np.abs(yaw_rate))),
        "path_timing_basis": ("retimed_fixed_heading_translation" if body_yaw is not None else "retimed_tangent_heading_necessary_condition_only"),
        "kinematic_screen_arc_spacing_m": float(sample_arc[1]-sample_arc[0]),
        "max_path_speed_mps": float(np.max(speed)),
        "max_path_acceleration_mps2": max_path_accel,
        "max_abs_steering_angle_rad": max_steer,
        "max_wheel_linear_speed_mps": max_wheel_linear,
        "max_wheel_angular_speed_radps": max_wheel_angular,
        "wheel_steering_angles_rad": first_angles,
        "wheel_positions_m": {k: [float(v[0]), float(v[1])] for k, v in wheel_positions.items()},
        "controller_model_verified": True,
        "controller_dynamics_verified": False,
        "wheel_contact_geometry_verified": False,
        "collision_envelope_verified": False,
        "execution_authorized": False,
    }


def goal_is_valid(goal, *, live_ready, static_ready):
    """Pure fail-closed RViz goal contract."""
    if not live_ready:
        return False, "live_localization_or_cloud_not_ready"
    if not static_ready:
        return False, "native_scan_static_pcd_not_ready"
    if str(goal.header.frame_id).lstrip("/") != "map":
        return False, "goal_frame_must_be_map"
    p = goal.pose.position
    if not all(math.isfinite(float(v)) for v in (p.x, p.y, p.z)):
        return False, "goal_nonfinite"
    if float(p.z) < -0.1:
        return False, "goal_z_below_scan_ground_guard"
    return True, "accepted"


def scan_output_is_fresh(last_processed_stamp_ns, latest_input_stamp_ns,
                         output_age_s, input_age_s, max_cloud_age_s,
                         max_scan_lag_s):
    """Accept bounded scan-processing lag while rejecting stale data."""
    if last_processed_stamp_ns is None or latest_input_stamp_ns is None:
        return False, None
    try:
        processed = int(last_processed_stamp_ns)
        latest = int(latest_input_stamp_ns)
        output_age = float(output_age_s)
        input_age = float(input_age_s)
        max_age = float(max_cloud_age_s)
        max_lag = float(max_scan_lag_s)
    except (TypeError, ValueError, OverflowError):
        return False, None
    values = (output_age, input_age, max_age, max_lag)
    if not all(math.isfinite(v) for v in values) or max_age <= 0.0 or max_lag <= 0.0:
        return False, None
    lag_s = (latest - processed) / 1e9
    fresh = (
        processed > 0 and latest >= processed
        and -0.2 <= output_age <= max_age
        and -0.2 <= input_age <= max_age
        and 0.0 <= lag_s <= max_lag
    )
    return bool(fresh), float(lag_s)


def trajectory_window_is_active(start_stamp_ns, now_ns, duration_s,
                                future_tolerance_s=0.25, end_grace_s=0.2):
    """Check whether a stamped B-spline is within its active time domain."""
    try:
        start = int(start_stamp_ns)
        now = int(now_ns)
        duration = float(duration_s)
        future_tolerance = float(future_tolerance_s)
        end_grace = float(end_grace_s)
    except (TypeError, ValueError, OverflowError):
        return False, None
    if (
        start <= 0 or now <= 0
        or not math.isfinite(duration) or duration <= 0.0
        or not math.isfinite(future_tolerance) or future_tolerance < 0.0
        or not math.isfinite(end_grace) or end_grace < 0.0
    ):
        return False, None
    age_s = (now - start) / 1e9
    if not math.isfinite(age_s):
        return False, None
    active = -future_tolerance <= age_s <= duration + end_grace
    return bool(active), float(age_s)


def sensor_cloud_stamp_gate(stamp_ns, now_ns, max_age_s,
                            previous_stamp_ns=None, future_tolerance_s=0.2):
    """Validate cloud age and monotonic source time without changing its stamp."""
    try:
        stamp = int(stamp_ns)
        now = int(now_ns)
        max_age = float(max_age_s)
        future_tolerance = float(future_tolerance_s)
        previous = None if previous_stamp_ns is None else int(previous_stamp_ns)
    except (TypeError, ValueError, OverflowError):
        return False, "cloud_stamp_invalid", None
    if (
        stamp <= 0 or now <= 0
        or not math.isfinite(max_age) or max_age <= 0.0
        or not math.isfinite(future_tolerance) or future_tolerance < 0.0
    ):
        return False, "cloud_stamp_invalid", None
    age_s = (now - stamp) / 1e9
    if not math.isfinite(age_s):
        return False, "cloud_stamp_invalid", None
    if age_s < -future_tolerance:
        return False, "cloud_stamp_in_future", float(age_s)
    if age_s > max_age:
        return False, "cloud_stamp_stale", float(age_s)
    if previous is not None and stamp <= previous:
        return False, "cloud_stamp_not_monotonic", float(age_s)
    return True, "accepted", float(age_s)


def stamped_data_is_fresh(stamp_ns, now_ns, max_age_s, future_tolerance_s=0.2):
    """Validate a sensor/source timestamp against the node's ROS clock."""
    try:
        stamp = int(stamp_ns)
        now = int(now_ns)
        max_age = float(max_age_s)
        future_tolerance = float(future_tolerance_s)
    except (TypeError, ValueError, OverflowError):
        return False, None
    if (
        stamp <= 0 or now <= 0
        or not math.isfinite(max_age) or max_age <= 0.0
        or not math.isfinite(future_tolerance) or future_tolerance < 0.0
    ):
        return False, None
    age_s = (now - stamp) / 1e9
    if not math.isfinite(age_s):
        return False, None
    return bool(-future_tolerance <= age_s <= max_age), float(age_s)


GROUND_CLEARANCE_M = 0.06


def ground_plane_height_band(points, ground_z, body_height, slope_x=0.0, slope_y=0.0):
    """Filter each point above its local floor; return JSON-safe display bounds."""
    points = np.asarray(points)
    floor = ground_z+slope_x*points[:, 0]+slope_y*points[:, 1]
    lower, upper = floor+GROUND_CLEARANCE_M, floor+body_height+.30
    band = points[(points[:, 2] > lower) & (points[:, 2] <= upper)]
    bounds = ([float(np.min(lower)), float(np.max(upper))] if len(points)
              else [float(ground_z+GROUND_CLEARANCE_M), float(ground_z+body_height+.30)])
    return band, bounds


def ground_z_from_body_pose(body_z, body_to_ground):
    """Derive the local ground z from map<-base_link z and the leg/wheel offset."""
    try:
        body = float(body_z)
        offset = float(body_to_ground)
    except (TypeError, ValueError, OverflowError):
        return None
    if not math.isfinite(body) or not math.isfinite(offset) or offset <= 0.0:
        return None
    ground = body - offset
    return float(ground) if math.isfinite(ground) else None


def evaluate_safety_gate(*, health_fresh, navigation_ready,
                         feasibility_fresh, feasibility_status,
                         candidate_review_ready, operator_hold,
                         physical_checks, dynamic_obstacle_fresh=False,
                         dynamic_obstacle_status="UNKNOWN"):
    """Report a review-only safety state; never authorize robot motion.

    Dynamic diagnostics are deliberately fail-closed: missing, stale, invalid,
    or candidate-bearing observations require review. This is a software
    acceptance gate only and never commands a stop or authorizes motion.
    """
    blockers = []
    dynamic_status = str(dynamic_obstacle_status)
    dynamic_status_valid = dynamic_status in (
        "NO_UNMATCHED_CLUSTERS", "CANDIDATES_AVAILABLE")
    if bool(operator_hold):
        blockers.append("operator_hold_active")
    if not bool(health_fresh):
        blockers.append("system_health_missing_or_stale")
    if not bool(navigation_ready):
        blockers.append("navigation_not_ready")
    if not bool(feasibility_fresh):
        blockers.append("candidate_feasibility_missing_or_stale")
    elif str(feasibility_status) != "NECESSARY_CONDITIONS_PASS":
        blockers.append("candidate_kinematic_screen_not_passed")
    if not bool(candidate_review_ready):
        blockers.append("candidate_review_feedback_incomplete")
    if not bool(dynamic_obstacle_fresh):
        blockers.append("dynamic_obstacle_status_missing_or_stale")
    elif not dynamic_status_valid:
        blockers.append("dynamic_obstacle_status_invalid_or_waiting")
    elif dynamic_status == "CANDIDATES_AVAILABLE":
        blockers.append("dynamic_obstacle_candidates_require_review")
    required = (
        "emergency_stop_chain_verified",
        "communication_loss_stop_verified",
        "localization_loss_stop_verified",
        "dynamic_obstacle_stop_verified",
        "manual_takeover_verified",
        "wheel_controller_mapping_verified",
        "wheel_contact_geometry_verified",
        "collision_envelope_verified",
        "braking_distance_verified",
    )
    checks = physical_checks if isinstance(physical_checks, dict) else {}
    missing = [name for name in required if checks.get(name) is not True]
    blockers.extend("physical_acceptance_missing:" + name for name in missing)
    if bool(operator_hold):
        status = "OPERATOR_HOLD"
    elif not bool(health_fresh) or not bool(navigation_ready):
        status = "NAVIGATION_BLOCKED"
    elif not bool(feasibility_fresh) or str(feasibility_status) != "NECESSARY_CONDITIONS_PASS":
        status = "CANDIDATE_NOT_READY"
    elif not bool(candidate_review_ready):
        status = "CANDIDATE_REVIEW_INCOMPLETE"
    elif not bool(dynamic_obstacle_fresh) or not dynamic_status_valid:
        status = "DYNAMIC_OBSTACLE_STATUS_NOT_READY"
    elif dynamic_status == "CANDIDATES_AVAILABLE":
        status = "DYNAMIC_OBSTACLE_REVIEW_REQUIRED"
    elif missing:
        status = "PHYSICAL_ACCEPTANCE_INCOMPLETE"
    else:
        status = "REVIEW_ONLY_NOT_AUTHORIZED"
    return {
        "status": status,
        "blockers": blockers,
        "physical_acceptance_missing": missing,
        "dynamic_obstacle_status": dynamic_status,
        "dynamic_obstacle_status_fresh": bool(dynamic_obstacle_fresh),
        "dynamic_obstacle_review_required": bool(dynamic_status == "CANDIDATES_AVAILABLE"),
        "execution_authorized": False,
        "actuator_output": "DISABLED",
        "safety_authorization": "NEVER",
    }
