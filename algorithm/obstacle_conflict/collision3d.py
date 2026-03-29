from __future__ import annotations

from typing import List, Optional, Tuple

from shapely.geometry import LineString, Point
from shapely.geometry.base import BaseGeometry

from obstacle_conflict.config import RiskThresholds
from obstacle_conflict.geo_utils import LocalProjection
from obstacle_conflict.models import BuildingObstacle, MountainObstacle, TowerObstacle

EPS = 1e-4


def _line_z_at_t(z0: float, z1: float, t: float) -> float:
    return z0 + t * (z1 - z0)


def _interval_overlap(a0: float, a1: float, b0: float, b1: float) -> bool:
    lo1, hi1 = min(a0, a1), max(a0, a1)
    lo2, hi2 = min(b0, b1), max(b0, b1)
    return max(lo1, lo2) <= min(hi1, hi2) + EPS


def _min_clearance_to_top(
    t_enter: float, t_exit: float, z0: float, z1: float, z_top: float
) -> float:
    """线段在 [t_enter, t_exit] 上相对顶面的最小净空（可负表示穿入）。"""
    z_at = [
        _line_z_at_t(z0, z1, t_enter),
        _line_z_at_t(z0, z1, t_exit),
    ]
    # 若顶面在弧段内，极值在端点（线性）
    return min(z - z_top for z in z_at)


def segment_extruded_polygon_conflict(
    p0_m: Tuple[float, float],
    p1_m: Tuple[float, float],
    z0: float,
    z1: float,
    footprint_m: BaseGeometry,
    z_obs_lo: float,
    z_obs_hi: float,
    thresholds: RiskThresholds,
) -> Optional[Tuple[Tuple[float, float, float], str, float]]:
    """
    三维线段 vs 竖直棱柱（多边形底面 × [z_lo,z_hi]）。
    返回 (conflict_point_lonlat_alt 需在调用方转回, risk_level, clearance_m) — 此处返回米制点与 clearance。
    """
    line = LineString([p0_m, p1_m])
    if line.length < EPS:
        return None
    inter = line.intersection(footprint_m)
    if inter.is_empty:
        return None

    if inter.geom_type == "Point":
        t = float(line.project(inter, normalized=True))
        z = _line_z_at_t(z0, z1, t)
        # 扩展检测范围至障碍物顶 + MEDIUM 阈值，覆盖净空余量不足但未穿入的情况
        effective_z_hi = z_obs_hi + thresholds.medium_below_m
        if not _interval_overlap(z, z, z_obs_lo, effective_z_hi):
            return None
        clearance = z - z_obs_hi
        risk = thresholds.classify_clearance(clearance)
        mx, my = float(inter.x), float(inter.y)
        return (mx, my, z), risk, clearance

    parts: List[LineString] = []
    if inter.geom_type == "LineString":
        parts = [inter]  # type: ignore
    elif inter.geom_type == "MultiLineString":
        parts = list(inter.geoms)  # type: ignore
    else:
        try:
            for g in inter.geoms:  # type: ignore
                if g.geom_type == "LineString":
                    parts.append(g)
        except Exception:
            return None

    best_clearance: Optional[float] = None
    best_t: float = 0.0
    best_pt_m: Tuple[float, float] = (0.0, 0.0)

    for seg in parts:
        if seg.length < EPS and seg.geom_type == "Point":
            continue
        # 原线上的参数 t in [0,1]
        t0 = line.project(Point(seg.coords[0]), normalized=True)
        t1 = line.project(Point(seg.coords[-1]), normalized=True)
        ta, tb = min(t0, t1), max(t0, t1)
        z_a = _line_z_at_t(z0, z1, ta)
        z_b = _line_z_at_t(z0, z1, tb)
        # 扩展检测范围至障碍物顶 + MEDIUM 阈值，覆盖净空余量不足但未穿入的情况
        effective_z_hi = z_obs_hi + thresholds.medium_below_m
        if not _interval_overlap(z_a, z_b, z_obs_lo, effective_z_hi):
            continue
        clearance = _min_clearance_to_top(ta, tb, z0, z1, z_obs_hi)
        if best_clearance is None or clearance < best_clearance:
            best_clearance = clearance
            best_t = (ta + tb) * 0.5
            mx, my = line.interpolate(best_t, normalized=True).coords[0][:2]
            best_pt_m = (mx, my)

    if best_clearance is None:
        return None

    risk = thresholds.classify_clearance(best_clearance)
    return (best_pt_m[0], best_pt_m[1], _line_z_at_t(z0, z1, best_t)), risk, best_clearance


def building_conflict(
    lon0: float,
    lat0: float,
    lon1: float,
    lat1: float,
    z0: float,
    z1: float,
    ob: BuildingObstacle,
    projection: LocalProjection,
    thresholds: RiskThresholds,
):
    from obstacle_conflict.spatial_index import _footprint_polygon_m

    p0 = projection.to_local(lon0, lat0)
    p1 = projection.to_local(lon1, lat1)
    fp = _footprint_polygon_m(ob.footprint, projection)
    z_lo = ob.base_elevation_m
    z_hi = ob.base_elevation_m + ob.height_m
    r = segment_extruded_polygon_conflict(p0, p1, z0, z1, fp, z_lo, z_hi, thresholds)
    if r is None:
        return None
    mx, my, zz = r[0]
    lon, lat = projection.to_lonlat(mx, my)
    return (lon, lat, zz), r[1], r[2], "建筑物"


def mountain_conflict(
    lon0: float,
    lat0: float,
    lon1: float,
    lat1: float,
    z0: float,
    z1: float,
    ob: MountainObstacle,
    projection: LocalProjection,
    thresholds: RiskThresholds,
):
    from obstacle_conflict.spatial_index import _footprint_polygon_m

    p0 = projection.to_local(lon0, lat0)
    p1 = projection.to_local(lon1, lat1)
    fp = _footprint_polygon_m(ob.footprint, projection)
    r = segment_extruded_polygon_conflict(p0, p1, z0, z1, fp, ob.z_min_m, ob.z_max_m, thresholds)
    if r is None:
        return None
    mx, my, zz = r[0]
    lon, lat = projection.to_lonlat(mx, my)
    return (lon, lat, zz), r[1], r[2], "山脉"


def tower_conflict(
    lon0: float,
    lat0: float,
    lon1: float,
    lat1: float,
    z0: float,
    z1: float,
    ob: TowerObstacle,
    projection: LocalProjection,
    thresholds: RiskThresholds,
):
    p0 = projection.to_local(lon0, lat0)
    p1 = projection.to_local(lon1, lat1)
    cx, cy = projection.to_local(ob.center[0], ob.center[1])
    disk = Point(cx, cy).buffer(ob.buffer_radius_m)
    z_lo = ob.base_elevation_m
    z_hi = ob.base_elevation_m + ob.tower_height_m
    r = segment_extruded_polygon_conflict(p0, p1, z0, z1, disk, z_lo, z_hi, thresholds)
    if r is None:
        return None
    mx, my, zz = r[0]
    lon, lat = projection.to_lonlat(mx, my)
    return (lon, lat, zz), r[1], r[2], "通信塔"
