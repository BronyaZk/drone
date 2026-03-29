from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from typing import Iterable, List, Tuple

from pyproj import CRS, Geod, Transformer

LonLat = Tuple[float, float]
_GEOD = Geod(ellps="WGS84")


def mean_latitude(points: Iterable[LonLat]) -> float:
    pts = list(points)
    if not pts:
        return 35.0
    return sum(p[1] for p in pts) / len(pts)


@dataclass(frozen=True)
class LocalProjection:
    ref_lon: float
    ref_lat: float
    _to_local: Transformer
    _to_lonlat: Transformer

    def to_local(self, lon: float, lat: float) -> Tuple[float, float]:
        x, y = self._to_local.transform(lon, lat)
        return float(x), float(y)

    def to_lonlat(self, x: float, y: float) -> LonLat:
        lon, lat = self._to_lonlat.transform(x, y)
        return float(lon), float(lat)


@lru_cache(maxsize=256)
def _build_local_projection(ref_lon: float, ref_lat: float) -> LocalProjection:
    crs_wgs84 = CRS.from_epsg(4326)
    local_crs = CRS.from_proj4(
        f"+proj=aeqd +lat_0={ref_lat} +lon_0={ref_lon} +datum=WGS84 +units=m +no_defs"
    )
    return LocalProjection(
        ref_lon=ref_lon,
        ref_lat=ref_lat,
        _to_local=Transformer.from_crs(crs_wgs84, local_crs, always_xy=True),
        _to_lonlat=Transformer.from_crs(local_crs, crs_wgs84, always_xy=True),
    )


def make_local_projection(points: Iterable[LonLat]) -> LocalProjection:
    pts = list(points)
    if not pts:
        return _build_local_projection(117.0, 36.7)
    ref_lon = sum(p[0] for p in pts) / len(pts)
    ref_lat = sum(p[1] for p in pts) / len(pts)
    return _build_local_projection(ref_lon, ref_lat)


def deg_lonlat_to_local_m(
    lon: float, lat: float, ref_lon: float, ref_lat: float
) -> Tuple[float, float]:
    return _build_local_projection(ref_lon, ref_lat).to_local(lon, lat)


def local_m_to_deg_lonlat(
    mx: float, my: float, ref_lon: float, ref_lat: float
) -> LonLat:
    return _build_local_projection(ref_lon, ref_lat).to_lonlat(mx, my)


def segment_length_m(a: LonLat, b: LonLat, ref_lat: float) -> float:
    _az12, _az21, dist_m = _GEOD.inv(a[0], a[1], b[0], b[1])
    return float(dist_m)


def interpolate_segment_samples(
    a: LonLat,
    b: LonLat,
    z0: float,
    z1: float,
    ref_lat: float,
    step_m: float,
    ) -> List[Tuple[float, float, float]]:
    """沿大圆近似直线按步长采样 (lon, lat, z)。"""
    dist = segment_length_m(a, b, ref_lat)
    if dist < 1e-6:
        return [(a[0], a[1], z0)]
    n = max(1, int(math.ceil(dist / step_m)))
    out: List[Tuple[float, float, float]] = []
    for i in range(n + 1):
        t = i / n
        lon = a[0] + t * (b[0] - a[0])
        lat = a[1] + t * (b[1] - a[1])
        z = z0 + t * (z1 - z0)
        out.append((lon, lat, z))
    return out


def conservative_buffer_bounds(lon: float, lat: float, radius_m: float) -> Tuple[float, float, float, float]:
    west, south, east, north = [], [], [], []
    for bearing in (0.0, 90.0, 180.0, 270.0):
        x_lon, x_lat, _ = _GEOD.fwd(lon, lat, bearing, radius_m)
        west.append(x_lon)
        east.append(x_lon)
        south.append(x_lat)
        north.append(x_lat)
    return min(west), min(south), max(east), max(north)
