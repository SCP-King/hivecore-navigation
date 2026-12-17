"""Gravity-constrained global relocalization with structure-only BBS scoring."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np
import open3d as o3d


def _yaw_mat4(x: float, y: float, z: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    t = np.eye(4, dtype=float)
    t[0, 0], t[0, 1] = c, -s
    t[1, 0], t[1, 1] = s, c
    t[0, 3], t[1, 3], t[2, 3] = float(x), float(y), float(z)
    return t


def _pose_yaw(t: np.ndarray) -> float:
    return math.atan2(float(t[1, 0]), float(t[0, 0]))


def _ang_diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def _pose_distinct(t1: np.ndarray, t2: np.ndarray,
                   min_xy_m: float = 1.5,
                   min_yaw_rad: float = math.radians(25.0)) -> bool:
    dxy = math.hypot(float(t1[0, 3] - t2[0, 3]),
                     float(t1[1, 3] - t2[1, 3]))
    return dxy > min_xy_m or _ang_diff(_pose_yaw(t1), _pose_yaw(t2)) > min_yaw_rad


@dataclass(frozen=True)
class AlignmentCheck:
    ok: bool
    tight_fitness: float
    tight_rmse: float
    struct_fitness: float
    struct_rmse: float
    z_err_m: float
    tilt_deg: float
    reason: str
    struct_outlier_ratio: float = 0.0


@dataclass(frozen=True)
class RelocResult:
    status: str
    transform: np.ndarray | None
    fitness: float
    rmse: float
    reason: str
    runner_up_fitness: float = 0.0
    struct_fitness: float = 0.0


class GlobalRelocalizerEngine:
    def __init__(
        self, map_cloud: o3d.geometry.PointCloud, *, voxel_m: float = 0.2,
        coarse_voxel_m: float = 0.5, grid_step_m: float = 1.0,
        yaw_bins: int = 24, max_correspondence_m: float = 0.6,
        max_iterations: int = 30, auto_min_fitness: float = 0.55,
        auto_max_rmse: float = 0.085, ambiguity_margin: float = 0.06,
        top_k: int = 10, struct_min_dz: float = 0.18,
        struct_max_dz: float = 2.20, verify_corr_m: float = 0.20,
        outlier_corr_m: float = 0.35, max_struct_outlier_ratio: float = 0.20,
        track_min_fitness: float = 0.38, track_max_rmse: float = 0.11,
        auto_min_struct_fitness: float = 0.50,
        track_min_struct_fitness: float = 0.35,
        max_tilt_deg: float = 10.0, max_z_err_m: float = 0.35,
        ground_plane: Sequence[float] | dict | None = None,
    ) -> None:
        self.map_cloud = map_cloud
        self.voxel_m = float(voxel_m)
        self.coarse_voxel_m = float(coarse_voxel_m)
        self.grid_step_m = float(grid_step_m)
        self.yaw_bins = max(8, int(yaw_bins))
        self.max_corr = float(max_correspondence_m)
        self.max_iter = max(10, int(max_iterations))
        self.auto_min_fitness = float(auto_min_fitness)
        self.auto_max_rmse = float(auto_max_rmse)
        self.auto_max_struct_rmse = max(self.auto_max_rmse + 0.02, 0.105)
        self.track_min_fitness = float(track_min_fitness)
        self.track_max_rmse = float(track_max_rmse)
        self.track_max_struct_rmse = max(self.track_max_rmse + 0.015, 0.125)
        self.auto_min_struct_fitness = float(auto_min_struct_fitness)
        self.track_min_struct_fitness = float(track_min_struct_fitness)
        self.verify_corr_m = float(verify_corr_m)
        self.outlier_corr_m = float(outlier_corr_m)
        self.max_struct_outlier_ratio = float(max_struct_outlier_ratio)
        self.struct_min_dz = float(struct_min_dz)
        self.struct_max_dz = float(struct_max_dz)
        self.max_tilt_deg = float(max_tilt_deg)
        self.max_z_err_m = float(max_z_err_m)
        self.ambiguity_margin = float(ambiguity_margin)
        self.top_k = max(2, int(top_k))
        self.ground_plane = self._parse_ground_plane(ground_plane)
        if not self.map_cloud.has_normals() and self.map_cloud.has_points():
            self.map_cloud.estimate_normals(
                search_param=o3d.geometry.KDTreeSearchParamHybrid(
                    radius=max(0.5, self.voxel_m * 3.0), max_nn=30))
        self.map_pts = np.asarray(self.map_cloud.points, dtype=float)
        self.global_floor_z = (float(np.percentile(self.map_pts[:, 2], 5))
                               if len(self.map_pts) else 0.0)
        self._floor_cells: dict[tuple[int, int], float] = {}
        self.map_struct_cloud = o3d.geometry.PointCloud()
        self._structure_fallback = False
        self._occ_grid = self._fine_occ_grid = None
        self._grid_origin = np.zeros(3)
        self._fine_grid_origin = np.zeros(3)
        self._grid_shape = self._fine_grid_shape = (0, 0, 0)
        self._candidates = np.zeros((0, 3), dtype=float)
        if len(self.map_pts) >= 50:
            self._build_lookup_structures()

    @staticmethod
    def _parse_ground_plane(value):
        if value is None:
            return None
        if isinstance(value, dict):
            value = value.get("ground_plane", value)
            if isinstance(value, dict):
                try:
                    return tuple(float(value[k]) for k in ("a", "b", "c"))
                except (KeyError, TypeError, ValueError):
                    return None
        try:
            vals = tuple(float(v) for v in value)
            return vals[:3] if len(vals) >= 3 else None
        except (TypeError, ValueError):
            return None

    def local_floor_z(self, x: float, y: float) -> float:
        key = (math.floor(float(x)), math.floor(float(y)))
        if key in self._floor_cells:
            return self._floor_cells[key]
        nearby = [self._floor_cells[(key[0] + dx, key[1] + dy)]
                  for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                  if (key[0] + dx, key[1] + dy) in self._floor_cells]
        if nearby:
            return float(np.median(nearby))
        if self.ground_plane is not None:
            a, b, c = self.ground_plane
            return a * float(x) + b * float(y) + c
        return self.global_floor_z

    def extract_structure_points(self, pts: np.ndarray,
                                 ref_floor_z: float) -> np.ndarray:
        pts = np.asarray(pts, dtype=float).reshape(-1, 3)
        dz = pts[:, 2] - float(ref_floor_z)
        return pts[(dz >= self.struct_min_dz) & (dz <= self.struct_max_dz)]

    @staticmethod
    def _make_occ(pts: np.ndarray, voxel: float):
        origin = pts.min(axis=0) - voxel * 2.0
        hi = pts.max(axis=0) + voxel * 2.0
        shape = np.ceil((hi - origin) / voxel).astype(int) + 1
        if int(np.prod(shape, dtype=np.int64)) > 8_000_000:
            origin = np.percentile(pts, 0.5, axis=0) - voxel * 2.0
            hi = np.percentile(pts, 99.5, axis=0) + voxel * 2.0
            shape = np.maximum(1, np.ceil((hi - origin) / voxel).astype(int) + 1)
        occ = np.zeros(tuple(int(v) for v in shape), dtype=bool)
        idx = np.floor((pts - origin) / voxel).astype(int)
        valid = np.all((idx >= 0) & (idx < shape), axis=1)
        idx = idx[valid]
        occ[idx[:, 0], idx[:, 1], idx[:, 2]] = True
        base = occ.copy()
        for axis in range(3):
            lo, hi_sl = [slice(None)] * 3, [slice(None)] * 3
            lo[axis], hi_sl[axis] = slice(1, None), slice(None, -1)
            occ[tuple(lo)] |= base[tuple(hi_sl)]
            occ[tuple(hi_sl)] |= base[tuple(lo)]
        return occ, origin, tuple(int(v) for v in shape)

    def _build_lookup_structures(self) -> None:
        pts = self.map_pts
        gx, gy = np.floor(pts[:, 0]).astype(int), np.floor(pts[:, 1]).astype(int)
        for key in set(zip(gx.tolist(), gy.tolist())):
            mask = (gx == key[0]) & (gy == key[1])
            if np.count_nonzero(mask) >= 3:
                self._floor_cells[key] = float(np.percentile(pts[mask, 2], 5))
        floors = np.asarray([self.local_floor_z(x, y) for x, y in pts[:, :2]])
        dz = pts[:, 2] - floors
        struct_pts = pts[(dz >= self.struct_min_dz) & (dz <= self.struct_max_dz)]
        self._structure_fallback = len(struct_pts) < 30
        if self._structure_fallback:
            struct_pts = pts
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(struct_pts)
        self.map_struct_cloud = cloud.voxel_down_sample(self.voxel_m)
        if self.map_struct_cloud.has_points():
            self.map_struct_cloud.estimate_normals(
                search_param=o3d.geometry.KDTreeSearchParamHybrid(
                    radius=max(0.5, self.voxel_m * 3.0), max_nn=30))
        scoring_pts = np.asarray(self.map_struct_cloud.points)
        self._occ_grid, self._grid_origin, self._grid_shape = self._make_occ(
            scoring_pts, self.coarse_voxel_m)
        self._fine_occ_grid, self._fine_grid_origin, self._fine_grid_shape = self._make_occ(
            scoring_pts, 0.25)
        self._candidates = np.asarray([
            ((ix + 0.5) * self.grid_step_m, (iy + 0.5) * self.grid_step_m, fz)
            for (ix, iy), fz in sorted(self._floor_cells.items())], dtype=float)

    @staticmethod
    def _score_grid(scan, transforms, occ, origin, shape, voxel):
        scores, inv = [], 1.0 / voxel
        for x, y, z, yaw in transforms:
            c, s = math.cos(yaw), math.sin(yaw)
            moved = np.column_stack((scan[:, 0] * c - scan[:, 1] * s + x,
                                     scan[:, 0] * s + scan[:, 1] * c + y,
                                     scan[:, 2] + z))
            idx = np.floor((moved - origin) * inv).astype(np.int32)
            valid = np.all((idx >= 0) & (idx < np.asarray(shape)), axis=1)
            hits = np.zeros(len(scan), dtype=bool)
            if np.any(valid):
                q = idx[valid]
                hits[valid] = occ[q[:, 0], q[:, 1], q[:, 2]]
            scores.append(float(hits.mean()))
        return scores

    def _project_to_4dof_ground(self, transform: np.ndarray,
                                 scan_floor_z: float, *, fine: bool = False) -> np.ndarray:
        t = np.asarray(transform, dtype=float).copy()
        yaw_r = _yaw_mat4(0, 0, 0, _pose_yaw(t))[:3, :3]
        if not fine:
            t[:3, :3], z_limit = yaw_r, self.max_z_err_m
        else:
            relative = yaw_r.T @ t[:3, :3]
            angle = math.acos(float(np.clip((np.trace(relative) - 1) * 0.5, -1, 1)))
            if angle > math.radians(5):
                scale = math.radians(5) / angle
                blend = (1 - scale) * np.eye(3) + scale * relative
                u, _, vh = np.linalg.svd(blend)
                relative = u @ vh
            t[:3, :3], z_limit = yaw_r @ relative, min(0.25, self.max_z_err_m)
        expected = self.local_floor_z(t[0, 3], t[1, 3]) - scan_floor_z
        t[2, 3] = float(np.clip(t[2, 3], expected - z_limit, expected + z_limit))
        return t

    def _source_cloud(self, pts):
        src = o3d.geometry.PointCloud()
        src.points = o3d.utility.Vector3dVector(np.asarray(pts, dtype=float))
        return src.voxel_down_sample(self.voxel_m)

    def _refine_icp(self, source_pts: np.ndarray, init_t: np.ndarray,
                    *, coarse: bool = True) -> tuple[np.ndarray, float, float]:
        src = self._source_cloud(source_pts)
        if not src.has_points():
            return np.asarray(init_t), 0.0, float("inf")
        scan_floor = float(np.percentile(source_pts[:, 2], 5))
        t = self._project_to_4dof_ground(init_t, scan_floor)
        if coarse:
            reg = o3d.pipelines.registration.registration_icp(
                src, self.map_cloud, max(1.5, self.max_corr * 2.5), t,
                o3d.pipelines.registration.TransformationEstimationPointToPoint(),
                o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=min(20, self.max_iter)))
            t = self._project_to_4dof_ground(reg.transformation, scan_floor)
        estimation = (o3d.pipelines.registration.TransformationEstimationPointToPlane()
                      if self.map_cloud.has_normals() else
                      o3d.pipelines.registration.TransformationEstimationPointToPoint())
        reg = o3d.pipelines.registration.registration_icp(
            src, self.map_cloud, self.max_corr, t, estimation,
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=self.max_iter))
        t = self._project_to_4dof_ground(reg.transformation, scan_floor, fine=True)
        ev = o3d.pipelines.registration.evaluate_registration(src, self.map_cloud, self.max_corr, t)
        return t, float(ev.fitness), float(ev.inlier_rmse)

    def verify_alignment(self, scan_pts: np.ndarray, transform: np.ndarray,
                         *, strict: bool = True) -> AlignmentCheck:
        pts, t = np.asarray(scan_pts, dtype=float).reshape(-1, 3), np.asarray(transform, dtype=float)
        if len(pts) < 3:
            return AlignmentCheck(False, 0, float("inf"), 0, float("inf"),
                                  float("inf"), float("inf"), "REJECTED_TIGHT_FIT")
        scan_floor = float(np.percentile(pts[:, 2], 5))
        tilt = math.degrees(math.acos(float(np.clip(t[2, 2], -1, 1))))
        expected_z = self.local_floor_z(t[0, 3], t[1, 3]) - scan_floor
        z_err = abs(float(t[2, 3]) - expected_z)
        if tilt > self.max_tilt_deg:
            return AlignmentCheck(False, 0, float("inf"), 0, float("inf"), z_err, tilt, "REJECTED_TILT")
        if z_err > self.max_z_err_m:
            return AlignmentCheck(False, 0, float("inf"), 0, float("inf"), z_err, tilt, "REJECTED_FLYING_Z")
        src = self._source_cloud(pts)
        ev = o3d.pipelines.registration.evaluate_registration(src, self.map_cloud, self.verify_corr_m, t)
        fit, rmse = float(ev.fitness), float(ev.inlier_rmse)
        min_fit = max(self.auto_min_fitness, 0.60) if strict else self.track_min_fitness
        max_rmse = self.auto_max_rmse if strict else self.track_max_rmse
        max_struct_rmse = (self.auto_max_struct_rmse if strict
                           else self.track_max_struct_rmse)
        if fit < min_fit:
            return AlignmentCheck(False, fit, rmse, 0, float("inf"), z_err, tilt, "REJECTED_TIGHT_FIT")
        if rmse > max_rmse:
            return AlignmentCheck(False, fit, rmse, 0, float("inf"), z_err, tilt, "REJECTED_TIGHT_RMSE")
        scan_struct = self.extract_structure_points(pts, scan_floor)
        struct_fit, struct_rmse, struct_outlier_ratio = 0.0, float("inf"), 0.0
        if len(scan_struct) >= 25 and len(self.map_struct_cloud.points) >= 30:
            src_struct_vox = self._source_cloud(scan_struct)
            sev = o3d.pipelines.registration.evaluate_registration(
                src_struct_vox, self.map_struct_cloud, self.verify_corr_m, t)
            struct_fit, struct_rmse = float(sev.fitness), float(sev.inlier_rmse)
            outlier_ev = o3d.pipelines.registration.evaluate_registration(
                src_struct_vox, self.map_struct_cloud, self.outlier_corr_m, t)
            struct_outlier_ratio = 1.0 - float(outlier_ev.fitness)
            if strict and struct_outlier_ratio > self.max_struct_outlier_ratio:
                return AlignmentCheck(False, fit, rmse, struct_fit, struct_rmse,
                                      z_err, tilt, "REJECTED_GHOST_WALLS",
                                      struct_outlier_ratio)
            min_struct = (max(self.auto_min_struct_fitness, 0.55) if strict
                          else self.track_min_struct_fitness)
            if struct_fit < min_struct or struct_rmse > max_struct_rmse:
                return AlignmentCheck(False, fit, rmse, struct_fit, struct_rmse,
                                      z_err, tilt, "REJECTED_WALL_MISMATCH",
                                      struct_outlier_ratio)
        return AlignmentCheck(True, fit, rmse, struct_fit, struct_rmse, z_err, tilt,
                              "OK", struct_outlier_ratio)

    def verify_map_points(self, pts_in_map: np.ndarray, pose_in_map: np.ndarray,
                          *, strict: bool = True,
                          tilt_pose: np.ndarray | None = None) -> AlignmentCheck:
        pose = np.asarray(pose_in_map, dtype=float)
        tilt_pose = pose if tilt_pose is None else np.asarray(tilt_pose, dtype=float)
        yaw_t = _yaw_mat4(*pose[:3, 3], _pose_yaw(pose))
        scan_grav = (np.asarray(pts_in_map) - pose[:3, 3]) @ yaw_t[:3, :3]
        check = self.verify_alignment(scan_grav, yaw_t, strict=strict)
        actual_tilt = math.degrees(
            math.acos(float(np.clip(tilt_pose[2, 2], -1, 1))))
        if actual_tilt > self.max_tilt_deg:
            return AlignmentCheck(False, check.tight_fitness, check.tight_rmse,
                                  check.struct_fitness, check.struct_rmse,
                                  check.z_err_m, actual_tilt, "REJECTED_TILT",
                                  check.struct_outlier_ratio)
        return AlignmentCheck(check.ok, check.tight_fitness, check.tight_rmse,
                              check.struct_fitness, check.struct_rmse,
                              check.z_err_m, actual_tilt, check.reason,
                              check.struct_outlier_ratio)

    def try_priors(self, scan_pts, priors):
        if len(scan_pts) < 50 or not self.map_cloud.has_points():
            return RelocResult("AUTO_REJECTED", None, 0, float("inf"), "insufficient points")
        scan_floor, attempts = float(np.percentile(scan_pts[:, 2], 5)), []
        for label, initial in priors:
            init = np.asarray(initial, dtype=float).copy()
            expected = self.local_floor_z(init[0, 3], init[1, 3]) - scan_floor
            if abs(init[2, 3] - expected) > 0.25:
                init[2, 3] = expected
            for coarse in (False, True):
                t, _, _ = self._refine_icp(scan_pts, init, coarse=coarse)
                check = self.verify_alignment(scan_pts, t, strict=True)
                attempts.append((check, t, label))
                if check.ok:
                    return RelocResult("AUTO_PRIOR_OK", t, check.tight_fitness, check.tight_rmse,
                                       f"prior={label} fitness={check.tight_fitness:.3f} "
                                       f"rmse={check.tight_rmse:.3f} struct={check.struct_fitness:.3f}",
                                       struct_fitness=check.struct_fitness)
        check, t, _ = max(attempts, key=lambda a: (a[0].struct_fitness or a[0].tight_fitness,
                                                   a[0].tight_fitness, -a[0].tight_rmse))
        return RelocResult("AUTO_REJECTED", t, check.tight_fitness, check.tight_rmse,
                           check.reason, struct_fitness=check.struct_fitness)

    def search_global(self, scan_pts: np.ndarray) -> RelocResult:
        if (len(scan_pts) < 50 or self._occ_grid is None or len(self._candidates) == 0):
            return RelocResult("AUTO_REJECTED", None, 0, float("inf"), "global search not ready")
        scan_floor = float(np.percentile(scan_pts[:, 2], 5))
        scan_struct = self.extract_structure_points(scan_pts, scan_floor)
        scoring_scan = scan_pts if self._structure_fallback else scan_struct
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(scoring_scan)
        scoring_scan = np.asarray(cloud.voxel_down_sample(max(0.25, self.voxel_m)).points)
        if len(scoring_scan) > 300:
            scoring_scan = scoring_scan[::max(1, len(scoring_scan) // 300)][:300]
        if len(scoring_scan) < 20:
            return RelocResult("AUTO_REJECTED", None, 0, float("inf"), "structure scan too sparse")
        coarse_hyp = [(cx, cy, floor - scan_floor, float(yaw))
                      for cx, cy, floor in self._candidates
                      for yaw in np.linspace(0, 2 * math.pi, self.yaw_bins, endpoint=False)]
        scored = []
        for i in range(0, len(coarse_hyp), 2048):
            block = coarse_hyp[i:i + 2048]
            values = self._score_grid(scoring_scan, block, self._occ_grid,
                                      self._grid_origin, self._grid_shape, self.coarse_voxel_m)
            scored.extend(zip(values, block))
        scored.sort(key=lambda item: item[0], reverse=True)
        coarse_top = []
        for score, hyp in scored:
            t = _yaw_mat4(*hyp)
            if all(_pose_distinct(t, old[2], 1.5, math.radians(35)) for old in coarse_top):
                coarse_top.append((score, hyp, t))
                if len(coarse_top) >= 20:
                    break
        offsets = (-0.5, -0.25, 0, 0.25, 0.5)
        yaw_offsets = tuple(math.radians(v) for v in (-10, -5, 0, 5, 10))
        fine_hyp = [(x + dx, y + dy,
                     self.local_floor_z(x + dx, y + dy) - scan_floor, yaw + da)
                    for _, (x, y, _, yaw), _ in coarse_top
                    for dx in offsets for dy in offsets for da in yaw_offsets]
        fine_scores = self._score_grid(scoring_scan, fine_hyp, self._fine_occ_grid,
                                       self._fine_grid_origin, self._fine_grid_shape, 0.25)
        selected = []
        for score, hyp in sorted(zip(fine_scores, fine_hyp), reverse=True):
            t = _yaw_mat4(*hyp)
            if all(_pose_distinct(t, old[2], 1.5, math.radians(35)) for old in selected):
                selected.append((score, hyp, t))
                if len(selected) >= self.top_k:
                    break
        # A corridor often gives nearly identical grid scores at opposite
        # headings.  Explicitly carry the opposite of each leading hypothesis
        # into ICP if Stage 2 did not retain an equivalent pose.
        for _, hyp, t in selected[:3]:
            opposite = _yaw_mat4(hyp[0], hyp[1], hyp[2], hyp[3] + math.pi)
            has_opposite = any(
                math.hypot(float(other[2][0, 3] - t[0, 3]),
                           float(other[2][1, 3] - t[1, 3])) <= 1.5
                and _ang_diff(_pose_yaw(other[2]), _pose_yaw(opposite)) <= math.radians(35)
                for other in selected)
            if not has_opposite:
                opposite_hyp = (hyp[0], hyp[1], hyp[2], hyp[3] + math.pi)
                opposite_score = self._score_grid(
                    scoring_scan, [opposite_hyp], self._fine_occ_grid,
                    self._fine_grid_origin, self._fine_grid_shape, 0.25)[0]
                selected.append((opposite_score, opposite_hyp, opposite))
        refined = []
        for _, _, init in selected:
            t, _, _ = self._refine_icp(scan_pts, init, coarse=False)
            refined.append((self.verify_alignment(scan_pts, t, strict=True), t))
        refined.sort(
            key=lambda item: (item[0].ok,
                              item[0].struct_fitness - 2.0 * item[0].tight_rmse,
                              item[0].tight_fitness),
            reverse=True)
        distinct = []
        for item in refined:
            if all(_pose_distinct(item[1], old[1], 1.5, math.radians(35)) for old in distinct):
                distinct.append(item)
        best, best_t = distinct[0]
        if not best.ok:
            return RelocResult("AUTO_REJECTED", best_t, best.tight_fitness, best.tight_rmse,
                               best.reason, struct_fitness=best.struct_fitness)
        best_score = best.struct_fitness or best.tight_fitness
        runner = distinct[1][0] if len(distinct) > 1 else None
        runner_score = (runner.struct_fitness or runner.tight_fitness) if runner else 0.0
        score_margin = best_score - runner_score
        runner_is_competitive = bool(
            runner and (runner.ok or score_margin < self.ambiguity_margin))
        if runner_is_competitive and score_margin < self.ambiguity_margin:
            return RelocResult("AUTO_AMBIGUOUS", None, best.tight_fitness, best.tight_rmse,
                               f"corridor_ambiguity top1={best_score:.3f} top2={runner_score:.3f}",
                               runner_up_fitness=runner_score, struct_fitness=best.struct_fitness)
        return RelocResult("AUTO_GLOBAL_OK", best_t, best.tight_fitness, best.tight_rmse,
                           f"global_locked fitness={best.tight_fitness:.3f} "
                           f"rmse={best.tight_rmse:.3f} struct={best.struct_fitness:.3f}",
                           runner_up_fitness=runner_score, struct_fitness=best.struct_fitness)
