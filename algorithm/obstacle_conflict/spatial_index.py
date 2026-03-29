from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Tuple

from shapely.geometry import LineString, Point, Polygon
from shapely.geometry.base import BaseGeometry

from obstacle_conflict.geo_utils import LocalProjection, conservative_buffer_bounds
from obstacle_conflict.models import BuildingObstacle, MountainObstacle, ObstacleUnion, TowerObstacle

BBox = Tuple[float, float, float, float]  # west, south, east, north in WGS84 degrees


def _footprint_polygon_m(
    footprint: List[Tuple[float, float]], projection: LocalProjection
) -> Polygon:
    pts = [projection.to_local(lo, la) for lo, la in footprint]
    if len(pts) >= 3 and pts[0] != pts[-1]:
        pts = pts + [pts[0]]
    return Polygon(pts)


def obstacle_envelope_m(ob: ObstacleUnion, projection: LocalProjection) -> BaseGeometry:
    if isinstance(ob, BuildingObstacle):
        return _footprint_polygon_m(ob.footprint, projection)
    if isinstance(ob, MountainObstacle):
        return _footprint_polygon_m(ob.footprint, projection)
    if isinstance(ob, TowerObstacle):
        cx, cy = projection.to_local(ob.center[0], ob.center[1])
        pt = Point(cx, cy)
        return pt.buffer(ob.buffer_radius_m)
    raise TypeError(type(ob))


def obstacle_bounds_deg(ob: ObstacleUnion) -> BBox:
    if isinstance(ob, BuildingObstacle):
        lons = [p[0] for p in ob.footprint]
        lats = [p[1] for p in ob.footprint]
        return min(lons), min(lats), max(lons), max(lats)
    if isinstance(ob, MountainObstacle):
        lons = [p[0] for p in ob.footprint]
        lats = [p[1] for p in ob.footprint]
        return min(lons), min(lats), max(lons), max(lats)
    if isinstance(ob, TowerObstacle):
        return conservative_buffer_bounds(ob.center[0], ob.center[1], ob.buffer_radius_m)
    raise TypeError(type(ob))


@dataclass
class IndexedObstacleStore:
    """
    R-tree 索引（rtree.index）用于百万级障碍物粗筛。
    索引存储 WGS84 保守包围盒，几何精确检测在请求级本地投影下进行。
    """

    obstacles: Dict[int, ObstacleUnion]
    _rtree: Any

    @classmethod
    def build(cls, obstacles: List[ObstacleUnion]) -> "IndexedObstacleStore":
        from rtree import index

        obs_map: Dict[int, ObstacleUnion] = {}
        p = index.Property()
        p.dimension = 2
        idx = index.Index(properties=p)
        for i, ob in enumerate(obstacles):
            env = obstacle_bounds_deg(ob)
            idx.insert(i, env)
            obs_map[i] = ob
        return cls(obstacles=obs_map, _rtree=idx)

    def query_bounds(self, bounds: BBox) -> List[ObstacleUnion]:
        return [self.obstacles[idx] for idx in self._rtree.intersection(bounds)]

    def count(self) -> int:
        return len(self.obstacles)

    def metadata(self) -> dict[str, Any]:
        return {
            "backend": "memory-rtree",
            "version": "memory",
            "row_count": len(self.obstacles),
        }
