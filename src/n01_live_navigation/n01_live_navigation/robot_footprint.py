"""URDF collision hull covering all wheel spins and ankle steering angles.

Each rotational sweep uses a circumscribed regular polygon. Its convex hull
contains the continuous circle, rather than joining samples with unsafe chords.
Leg positions remain measured; fresh joints are required by the publisher.
"""
import math
import numpy as np
from scipy.spatial import ConvexHull

ENVIRONMENT_MARGIN = .02


def rotation_sweep(points, center, axis, steps=36, max_angle=math.pi):
    p = np.asarray(points, float) - center
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    axial = (p @ axis)[:, None] * axis
    radial = p - axial
    tangent = np.cross(axis, radial)
    if max_angle >= math.pi - 1e-6:
        angles = np.arange(steps) * 2 * math.pi / steps
        outer = 1.0 / math.cos(math.pi / steps)
    else:
        n = max(4, int(math.ceil(steps * max_angle / math.pi)))
        angles = np.linspace(-max_angle, max_angle, n + 1)
        outer = 1.0 / math.cos(max_angle / n)
    return (center + axial[:, None, :] + outer * (
        radial[:, None, :] * np.cos(angles)[None, :, None]
        + tangent[:, None, :] * np.sin(angles)[None, :, None]
    )).reshape(-1, 3)


def _sweep_axis_profile(points, center, axis, steps=16):
    """Exact circumscribed 360-deg revolution around a 3D axis using extremal (axial, r) profile."""
    rel = np.asarray(points, float) - center
    u = np.asarray(axis, float)
    u = u / np.linalg.norm(u)
    a = rel @ u
    rad_vec = rel - a[:, None] * u
    r = np.linalg.norm(rad_vec, axis=1)
    # Pick an orthonormal basis (e1, e2) perpendicular to u.
    ref = np.array([1.0, 0.0, 0.0]) if abs(u[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(u, ref)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(u, e1)
    # Reduce to convex envelope in (axial, radial) so dense meshes stay O(10) points.
    ar = np.column_stack((a, r))
    if len(ar) > 8:
        try:
            ar_sym = np.vstack((ar, np.column_stack((a, -r))))
            hull_idx = ConvexHull(ar_sym).vertices
            ar = ar_sym[hull_idx]
            ar = ar[ar[:, 1] >= -1e-9]
            ar[:, 1] = np.maximum(ar[:, 1], 0.0)
        except Exception:
            ar = np.array([[a.min(), r.max()], [a.max(), r.max()]])
    angles = np.arange(steps) * 2 * math.pi / steps
    outer = 1.0 / math.cos(math.pi / steps)
    c = (outer * np.cos(angles))[None, :, None]
    s = (outer * np.sin(angles))[None, :, None]
    pts = (
        center
        + ar[:, 0:1, None] * u[None, None, :]
        + ar[:, 1:2, None] * (c * e1[None, None, :] + s * e2[None, None, :])
    )
    return pts.reshape(-1, 3)


def sweep_joints(model, fresh):
    joints={}
    for _,name,kind,_,_ in model.parents.values():
        if kind=='fixed':continue
        if kind=='continuous' or name.endswith('_ankle_yaw'):
            # These variables are analytically swept over their full range;
            # zero is only the sweep's reference angle, not measured feedback.
            joints[name]=0.
        elif name not in fresh or not math.isfinite(fresh[name]):
            raise ValueError('urdf_leg_joint_stale_or_missing:'+name)
        else:joints[name]=fresh[name]
    return joints


def steering_hull(model, joints, max_steer_rad=math.pi):
    """Exact circumscribed 2D footprint hull from the live URDF mesh model.

    Continuous wheel joints are swept 360 deg around their true 3D spin axis
    (preserving real tire width instead of inflating a 3D diagonal disk).
    Ankle-yaw links are swept over [-max_steer_rad, +max_steer_rad] around
    their true 3D ankle-yaw joint axis. Default max_steer_rad=pi covers full
    360-deg steering; translating execution can pass e.g. pi/4 (±45 deg).
    """
    max_steer_rad = float(np.clip(max_steer_rad, 0.0, math.pi))
    ref_joints = dict(joints)
    for _, name, kind, _, _ in model.parents.values():
        if kind == 'continuous' or name.endswith('_ankle_yaw'):
            ref_joints[name] = 0.0
    model.transforms_for(ref_joints)
    shapes = []
    for link, t, points in model.shapes:
        frame = model.transforms[link] @ t
        p = points @ frame[:3, :3].T + frame[:3, 3]
        # Walk up kinematic chain from link to base_link, collecting wheel-spin
        # and ankle-yaw joints in inner-to-outer order.
        wheel_joint = None
        ankle_joint = None
        child = link
        while child != 'base_link':
            parent, name, kind, _, axis = model.parents[child]
            if kind == 'continuous' and wheel_joint is None:
                wheel_joint = (child, axis)
            if name.endswith('_ankle_yaw') and ankle_joint is None:
                ankle_joint = (child, axis)
            child = parent
        if wheel_joint is not None:
            w_child, w_axis = wheel_joint
            w_tf = model.transforms[w_child]
            p = _sweep_axis_profile(p, w_tf[:3, 3], w_tf[:3, :3] @ w_axis, steps=16)
        if ankle_joint is not None and len(p):
            a_child, a_axis = ankle_joint
            a_tf = model.transforms[a_child]
            if max_steer_rad > 1e-6:
                p = rotation_sweep(
                    p, a_tf[:3, 3], a_tf[:3, :3] @ a_axis,
                    steps=24, max_angle=max_steer_rad,
                )
        xy = p[:, :2]
        if len(xy) >= 3:
            try:
                xy = xy[np.unique(ConvexHull(xy).vertices)]
            except Exception:
                pass
        if len(xy):
            shapes.append(xy)
    if not shapes:
        raise ValueError('urdf_footprint_empty')
    all_points = np.concatenate(shapes)
    return all_points[ConvexHull(all_points).vertices]

def polygon_hits(points, polygon, margin=ENVIRONMENT_MARGIN):
    """Point inside convex CCW polygon or within rounded edge margin."""
    q=np.asarray(points,float).reshape(-1,2);p=np.asarray(polygon,float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<3 or not np.isfinite(p).all():
        raise ValueError('invalid_urdf_footprint')
    b=np.roll(p,-1,axis=0);edge=b-p;length=np.sum(edge*edge,axis=1)
    if np.any(length<1e-14):raise ValueError('degenerate_urdf_footprint')
    normal=np.column_stack((edge[:,1],-edge[:,0]))/np.sqrt(length)[:,None]
    signed=q@normal.T-np.sum(p*normal,axis=1)
    outside=signed.max(axis=1)
    hit=outside<=1e-10
    near=(outside>1e-10)&(outside<=margin+1e-10)
    if near.any():
        v=q[near,None,:]-p[None,:,:]
        t=np.clip(np.sum(v*edge[None,:,:],axis=2)/length,0,1)
        distance=np.sum((v-t[:,:,None]*edge[None,:,:])**2,axis=2).min(axis=1)
        hit[near]=distance<=margin*margin+1e-12
    return hit



def describe(polygon):
    return dict(model='urdf_steering_hull',vertices_m=np.asarray(polygon).tolist(),
                environment_margin_m=ENVIRONMENT_MARGIN,
                steering_coverage='all_ankle_angles_and_wheel_spins',
                basis='runtime_urdf_and_measured_leg_joints')
