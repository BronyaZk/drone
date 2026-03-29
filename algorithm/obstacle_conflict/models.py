from __future__ import annotations

import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, List, Literal, Optional, Tuple, Union

# 经纬度坐标 (WGS84 度) + 椭球高或相对高度场，与 DEM 一致即可
LonLat = Tuple[float, float]


@dataclass
class RouteWaypoint:
    lon: float
    lat: float
    altitude_m: float  # 航点高度 (m)，与 DEM 同一垂直基准


@dataclass
class BuildingObstacle:
    obstacle_id: str
    footprint: List[LonLat]  # 底面多边形顶点 (闭合与否均可，内部会处理)
    base_elevation_m: float
    height_m: float


@dataclass
class TowerObstacle:
    obstacle_id: str
    center: LonLat
    tower_height_m: float
    base_elevation_m: float
    buffer_radius_m: float


@dataclass
class MountainObstacle:
    obstacle_id: str
    footprint: List[LonLat]
    z_min_m: float
    z_max_m: float


ObstacleUnion = Union[BuildingObstacle, TowerObstacle, MountainObstacle]


@dataclass
class Airspace3D:
    """圆形或多边形 + 统一顶底高的简易三维空域体。"""

    kind: Literal["circle", "polygon"]
    floor_m: float
    ceiling_m: float
    # circle: center + radius_m; polygon: vertices
    center: Optional[LonLat] = None
    radius_m: Optional[float] = None
    polygon: Optional[List[LonLat]] = None


@dataclass
class DEMRaster:
    """
    DEM 栅格：左上角原点，向东为列、向南为行（与常见 GeoTIFF 一致）。
    elevations_m: 形状 (nrows, ncols)
    """

    elevations_m: Any  # numpy ndarray
    bounds: Tuple[float, float, float, float]  # west, south, east, north (度)
    resolution_m: float

    def __post_init__(self) -> None:
        import numpy as np

        self.elevations_m = np.asarray(self.elevations_m, dtype=np.float64)


class GeoTIFFDEM:
    """基于 GeoTIFF 的 DEM 数据源，按需懒加载栅格与坐标转换器。"""

    def __init__(self, path: str | Path, band: int = 1):
        self.path = Path(path)
        self.band = band
        self._local = threading.local()

    def _resources(self):
        import rasterio
        from pyproj import CRS, Transformer

        dataset = getattr(self._local, "dataset", None)
        if dataset is None:
            dataset = rasterio.open(self.path)
            self._local.dataset = dataset

        transformer = getattr(self._local, "transformer", None)
        if transformer is None:
            transformer = Transformer.from_crs(CRS.from_epsg(4326), dataset.crs, always_xy=True)
            self._local.transformer = transformer
        return dataset, transformer

    def sample(self, lon: float, lat: float) -> float:
        from rasterio.windows import Window

        dataset, transformer = self._resources()
        x, y = transformer.transform(lon, lat)
        col_f, row_f = (~dataset.transform) * (x, y)

        width = dataset.width
        height = dataset.height
        if not (0.0 <= col_f <= width - 1 and 0.0 <= row_f <= height - 1):
            raise ValueError(f"坐标 ({lon}, {lat}) 超出 DEM 范围")

        col0 = int(max(0, min(width - 2, col_f)))
        row0 = int(max(0, min(height - 2, row_f)))
        tx = col_f - col0
        ty = row_f - row0

        block = dataset.read(self.band, window=Window(col0, row0, 2, 2), boundless=False)
        if block.shape != (2, 2):
            raise ValueError("DEM 查询窗口无效")

        z00 = float(block[0, 0])
        z10 = float(block[0, 1])
        z01 = float(block[1, 0])
        z11 = float(block[1, 1])

        z0_ = z00 * (1 - tx) + z10 * tx
        z1_ = z01 * (1 - tx) + z11 * tx
        return float(z0_ * (1 - ty) + z1_ * ty)

    def status(self) -> dict[str, Any]:
        return {
            "path": str(self.path),
            "exists": self.path.exists(),
            "band": self.band,
        }


@dataclass
class ConflictItem:
    obstacle_id: str
    obstacle_type: str  # 建筑物 / 通信塔 / 山脉 / 地形
    conflict_point: Tuple[float, float, float]  # lon, lat, alt_m
    conflict_type: Literal["OBSTACLE_PENETRATION", "ALTITUDE_TOO_LOW"]
    risk_level: Literal["HIGH", "MEDIUM", "LOW"]
    description: str


@dataclass
class ConflictReport:
    has_conflict: bool
    conflict_list: List[ConflictItem] = field(default_factory=list)


DEMSupport = Union[DEMRaster, GeoTIFFDEM]
