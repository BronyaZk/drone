from __future__ import annotations

from typing import TYPE_CHECKING, Any, List, Optional, Sequence, Tuple

if TYPE_CHECKING:
    from obstacle_conflict.models import Airspace3D

from obstacle_conflict.config import RuleEngineParams
from obstacle_conflict.dem_query import sample_ground_elevation_m
from obstacle_conflict.geo_utils import (
    LocalProjection,
    conservative_buffer_bounds,
    interpolate_segment_samples,
    make_local_projection,
)
from obstacle_conflict.models import (
    BuildingObstacle,
    ConflictItem,
    ConflictReport,
    DEMSupport,
    MountainObstacle,
    ObstacleUnion,
    RouteWaypoint,
    TowerObstacle,
)

_RISK_ORDER = {"HIGH": 0, "MEDIUM": 1, "LOW": 2}


def _sort_conflicts(items: List[ConflictItem]) -> List[ConflictItem]:
    return sorted(items, key=lambda x: (_RISK_ORDER.get(x.risk_level, 9), x.obstacle_id))


def _segment_checks(
    lon0: float,
    lat0: float,
    lon1: float,
    lat1: float,
    z0: float,
    z1: float,
    store: Any,
    projection: LocalProjection,
    params: RuleEngineParams,
) -> List[ConflictItem]:
    from obstacle_conflict.collision3d import building_conflict, mountain_conflict, tower_conflict

    out: List[ConflictItem] = []
    th = params.risk_thresholds
    bounds = (min(lon0, lon1), min(lat0, lat1), max(lon0, lon1), max(lat0, lat1))

    for ob in store.query_bounds(bounds):
        res = None
        if isinstance(ob, BuildingObstacle):
            res = building_conflict(lon0, lat0, lon1, lat1, z0, z1, ob, projection, th)
        elif isinstance(ob, TowerObstacle):
            res = tower_conflict(lon0, lat0, lon1, lat1, z0, z1, ob, projection, th)
        elif isinstance(ob, MountainObstacle):
            res = mountain_conflict(lon0, lat0, lon1, lat1, z0, z1, ob, projection, th)
        if res is None:
            continue
        pt, risk, clearance, otype = res[0], res[1], res[2], res[3]
        desc = (
            f"航段与{otype}三维相交，净空余量约 {clearance:.1f} m "
            f"(阈值 HIGH<{th.high_below_m}m / MEDIUM<{th.medium_below_m}m)"
        )
        out.append(
            ConflictItem(
                obstacle_id=ob.obstacle_id,
                obstacle_type=otype,
                conflict_point=(pt[0], pt[1], pt[2]),
                conflict_type="OBSTACLE_PENETRATION",
                risk_level=risk,  # type: ignore
                description=desc,
            )
        )
    return out


def _airspace_obstacle_checks(
    airspace: "Airspace3D",
    store: Any,
    projection: LocalProjection,
    params: RuleEngineParams,
) -> List[ConflictItem]:
    from shapely.geometry import Point

    from obstacle_conflict.spatial_index import _footprint_polygon_m, obstacle_envelope_m

    if airspace.kind == "circle":
        if airspace.center is None or airspace.radius_m is None:
            raise ValueError("circle airspace requires center and radius_m")
        cx, cy = projection.to_local(airspace.center[0], airspace.center[1])
        airspace_footprint = Point(cx, cy).buffer(airspace.radius_m)
        candidate_bounds = conservative_buffer_bounds(airspace.center[0], airspace.center[1], airspace.radius_m)
    elif airspace.kind == "polygon":
        if not airspace.polygon:
            raise ValueError("polygon airspace requires polygon vertices")
        airspace_footprint = _footprint_polygon_m(airspace.polygon, projection)
        lons = [p[0] for p in airspace.polygon]
        lats = [p[1] for p in airspace.polygon]
        candidate_bounds = (min(lons), min(lats), max(lons), max(lats))
    else:
        raise ValueError(f"unsupported airspace kind: {airspace.kind}")

    out: List[ConflictItem] = []
    th = params.risk_thresholds
    for ob in store.query_bounds(candidate_bounds):
        ob_env = obstacle_envelope_m(ob, projection)
        inter = airspace_footprint.intersection(ob_env)
        if inter.is_empty:
            continue

        if isinstance(ob, BuildingObstacle):
            z_lo = ob.base_elevation_m
            z_hi = ob.base_elevation_m + ob.height_m
            otype = "建筑物"
        elif isinstance(ob, TowerObstacle):
            z_lo = ob.base_elevation_m
            z_hi = ob.base_elevation_m + ob.tower_height_m
            otype = "通信塔"
        elif isinstance(ob, MountainObstacle):
            z_lo = ob.z_min_m
            z_hi = ob.z_max_m
            otype = "山脉"
        else:
            continue

        overlap_lo = max(airspace.floor_m, z_lo)
        overlap_hi = min(airspace.ceiling_m, z_hi)
        if overlap_lo > overlap_hi:
            continue

        clearance = airspace.floor_m - z_hi
        risk = th.classify_clearance(clearance)

        rp = inter.representative_point()
        lon, lat = projection.to_lonlat(float(rp.x), float(rp.y))
        desc = (
            f"空域与{otype}三维包围体相交，净空余量约 {clearance:.1f} m "
            f"(阈值 HIGH<{th.high_below_m}m / MEDIUM<{th.medium_below_m}m)"
        )
        out.append(
            ConflictItem(
                obstacle_id=ob.obstacle_id,
                obstacle_type=otype,
                conflict_point=(lon, lat, overlap_lo),
                conflict_type="OBSTACLE_PENETRATION",
                risk_level=risk,  # type: ignore[arg-type]
                description=desc,
            )
        )
    return out


def _dem_low_altitude(
    samples: Sequence[Tuple[float, float, float]],
    dem: DEMSupport,
    safety_m: float,
    thresholds,
) -> List[ConflictItem]:
    out: List[ConflictItem] = []
    for lon, lat, alt in samples:
        try:
            g = sample_ground_elevation_m(dem, lon, lat)
        except ValueError:
            continue
        margin = alt - (g + safety_m)
        if margin >= 0:
            continue
        shortfall = (g + safety_m) - alt
        if shortfall >= thresholds.medium_below_m:
            rlv = "HIGH"
        elif shortfall >= thresholds.high_below_m:
            rlv = "MEDIUM"
        else:
            rlv = "LOW"
        desc = (
            f"航点高度 {alt:.1f} m 低于地面 {g:.1f} m + 安全余量 {safety_m:.1f} m "
            f"(不足约 {shortfall:.1f} m)"
        )
        out.append(
            ConflictItem(
                obstacle_id="DEM",
                obstacle_type="地形",
                conflict_point=(lon, lat, alt),
                conflict_type="ALTITUDE_TOO_LOW",
                risk_level=rlv,  # type: ignore
                description=desc,
            )
        )
    return out


def detect_obstacle_conflicts(
    waypoints: Sequence[RouteWaypoint],
    obstacles: Sequence[ObstacleUnion],
    dem: Optional[DEMSupport],
    params: Optional[RuleEngineParams] = None,
    airspace: Optional["Airspace3D"] = None,
) -> ConflictReport:
    """
    R21：三维障碍物冲突 + DEM 离地安全检测。
    airspace 支持圆形/多边形三维空域体与障碍物联合校验。
    """
    from obstacle_conflict.spatial_index import IndexedObstacleStore

    params = params or RuleEngineParams()
    if len(waypoints) < 2 and dem is None and not obstacles and airspace is None:
        return ConflictReport(has_conflict=False, conflict_list=[])

    lats = [w.lat for w in waypoints]
    lons = [w.lon for w in waypoints]
    if airspace is not None:
        if airspace.center is not None:
            lons.append(airspace.center[0])
            lats.append(airspace.center[1])
        if airspace.polygon:
            lons.extend(p[0] for p in airspace.polygon)
            lats.extend(p[1] for p in airspace.polygon)
    projection = make_local_projection(list(zip(lons, lats)))

    conflicts: List[ConflictItem] = []

    store: Optional[Any] = None
    if obstacles:
        store = IndexedObstacleStore.build(list(obstacles))

    if store is not None:
        if airspace is not None:
            conflicts.extend(_airspace_obstacle_checks(airspace, store, projection, params))
        for i in range(len(waypoints) - 1):
            a, b = waypoints[i], waypoints[i + 1]
            conflicts.extend(
                _segment_checks(
                    a.lon,
                    a.lat,
                    b.lon,
                    b.lat,
                    a.altitude_m,
                    b.altitude_m,
                    store,
                    projection,
                    params,
                )
            )

    if dem is not None:
        for i in range(len(waypoints) - 1):
            a, b = waypoints[i], waypoints[i + 1]
            samples = interpolate_segment_samples(
                (a.lon, a.lat),
                (b.lon, b.lat),
                a.altitude_m,
                b.altitude_m,
                projection.ref_lat,
                params.sampling_interval_m,
            )
            conflicts.extend(
                _dem_low_altitude(samples, dem, params.safety_clearance_m, params.risk_thresholds)
            )
        if len(waypoints) == 1:
            w0 = waypoints[0]
            conflicts.extend(
                _dem_low_altitude(
                    [(w0.lon, w0.lat, w0.altitude_m)],
                    dem,
                    params.safety_clearance_m,
                    params.risk_thresholds,
                )
            )

    # 去重：同一 obstacle_id + 类型保留风险最高的一条（可选简化：保留全部由业务决定）
    merged = _dedupe_conflicts(conflicts)
    merged = _sort_conflicts(merged)
    return ConflictReport(has_conflict=len(merged) > 0, conflict_list=merged)


class ObstacleConflictDetector:
    """
    生产级检测器：障碍物 R-tree 索引一次构建，支持高频请求复用。

    适用于固定障碍物库 + 高并发检测场景（满足 KPI-6 ≥ 80 QPS）。
    索引构建后线程安全（只读查询），可在多线程环境中共享同一实例。

    示例::

        detector = ObstacleConflictDetector(obstacles, ref_lon=117.0, ref_lat=36.7)
        report = detector.detect(waypoints, dem=dem)
    """

    def __init__(
        self,
        obstacles: Sequence[ObstacleUnion],
        ref_lon: float,
        ref_lat: float,
        params: Optional[RuleEngineParams] = None,
    ) -> None:
        from obstacle_conflict.spatial_index import IndexedObstacleStore

        self.params = params or RuleEngineParams()
        self._store: Optional[Any] = IndexedObstacleStore.build(list(obstacles)) if obstacles else None
        self._store_kind = "memory"

    @classmethod
    def from_sqlite(
        cls,
        db_path: str,
        ref_strategy: str = "local_aeqd",
        params: Optional[RuleEngineParams] = None,
    ) -> "ObstacleConflictDetector":
        from obstacle_conflict.sqlite_store import SqliteObstacleStore

        detector = cls.__new__(cls)
        detector.params = params or RuleEngineParams()
        detector._store = SqliteObstacleStore(db_path)
        detector._store_kind = "sqlite"
        detector._ref_strategy = ref_strategy
        return detector

    def detect(
        self,
        waypoints: Sequence[RouteWaypoint],
        dem: Optional[DEMSupport] = None,
        airspace: Optional["Airspace3D"] = None,
        params: Optional[RuleEngineParams] = None,
    ) -> ConflictReport:
        """复用预建索引执行检测，不重建 R-tree，适合高频调用。"""
        p = params or self.params
        conflicts: List[ConflictItem] = []
        points: list[Tuple[float, float]] = [(wp.lon, wp.lat) for wp in waypoints]
        if airspace is not None:
            if airspace.center is not None:
                points.append(airspace.center)
            if airspace.polygon:
                points.extend(airspace.polygon)
        projection = make_local_projection(points)

        if self._store is not None:
            if airspace is not None:
                conflicts.extend(_airspace_obstacle_checks(airspace, self._store, projection, p))
            for i in range(len(waypoints) - 1):
                a, b = waypoints[i], waypoints[i + 1]
                conflicts.extend(
                    _segment_checks(
                        a.lon,
                        a.lat,
                        b.lon,
                        b.lat,
                        a.altitude_m,
                        b.altitude_m,
                        self._store,
                        projection,
                        p,
                    )
                )

        if dem is not None:
            for i in range(len(waypoints) - 1):
                a, b = waypoints[i], waypoints[i + 1]
                samples = interpolate_segment_samples(
                    (a.lon, a.lat), (b.lon, b.lat),
                    a.altitude_m, b.altitude_m,
                    projection.ref_lat, p.sampling_interval_m,
                )
                conflicts.extend(_dem_low_altitude(samples, dem, p.safety_clearance_m, p.risk_thresholds))
            if len(waypoints) == 1:
                w0 = waypoints[0]
                conflicts.extend(
                    _dem_low_altitude(
                        [(w0.lon, w0.lat, w0.altitude_m)], dem, p.safety_clearance_m, p.risk_thresholds
                    )
                )

        merged = _dedupe_conflicts(conflicts)
        merged = _sort_conflicts(merged)
        return ConflictReport(has_conflict=len(merged) > 0, conflict_list=merged)

    def metadata(self) -> dict[str, Any]:
        if self._store is None:
            return {"backend": "empty", "version": None, "row_count": 0}
        if hasattr(self._store, "metadata"):
            return self._store.metadata()
        return {"backend": self._store_kind, "version": "memory", "row_count": self._store.count()}


def _dedupe_conflicts(items: List[ConflictItem]) -> List[ConflictItem]:
    best: dict = {}
    for it in items:
        if it.obstacle_id == "DEM":
            # 地形：不同位置的低空告警各自独立保留，按空间网格去重（精度 ~11m）
            key = (
                it.obstacle_id,
                it.conflict_type,
                it.obstacle_type,
                round(it.conflict_point[0], 4),
                round(it.conflict_point[1], 4),
            )
        else:
            # 实体障碍物：同一障碍物只保留风险最高的一条
            key = (it.obstacle_id, it.conflict_type, it.obstacle_type)
        old = best.get(key)
        if old is None or _RISK_ORDER[it.risk_level] < _RISK_ORDER[old.risk_level]:
            best[key] = it
    return list(best.values())
