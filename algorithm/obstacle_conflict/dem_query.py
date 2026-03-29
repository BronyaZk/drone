from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import numpy as np

from obstacle_conflict.models import DEMRaster, GeoTIFFDEM


def _sample_array_dem(dem: DEMRaster, lon: float, lat: float) -> float:
    """
    双线性插值查询 DEM 地面高程 (m)。
    假设栅格等间距，bounds 为 west, south, east, north。
    """
    import numpy as np

    w, s, e, n = dem.bounds
    arr = dem.elevations_m
    nrows, ncols = arr.shape
    if ncols < 2 or nrows < 2:
        raise ValueError("DEM 至少需要 2x2 栅格")

    if not (w <= lon <= e and s <= lat <= n):
        raise ValueError(f"坐标 ({lon}, {lat}) 超出 DEM 范围")

    fx = (lon - w) / (e - w) * (ncols - 1)
    fy = (n - lat) / (n - s) * (nrows - 1)

    x0 = int(np.floor(fx))
    y0 = int(np.floor(fy))
    x0 = min(max(x0, 0), ncols - 2)
    y0 = min(max(y0, 0), nrows - 2)
    x1 = x0 + 1
    y1 = y0 + 1

    tx = fx - x0
    ty = fy - y0

    z00 = arr[y0, x0]
    z10 = arr[y0, x1]
    z01 = arr[y1, x0]
    z11 = arr[y1, x1]

    z0_ = z00 * (1 - tx) + z10 * tx
    z1_ = z01 * (1 - tx) + z11 * tx
    return float(z0_ * (1 - ty) + z1_ * ty)


def sample_ground_elevation_m(dem: DEMRaster | GeoTIFFDEM, lon: float, lat: float) -> float:
    if isinstance(dem, GeoTIFFDEM):
        return dem.sample(lon, lat)
    return _sample_array_dem(dem, lon, lat)
