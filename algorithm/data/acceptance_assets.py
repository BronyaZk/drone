from __future__ import annotations

import math
from pathlib import Path
from typing import Iterator

from pyproj import Geod

from obstacle_conflict.models import BuildingObstacle, MountainObstacle, ObstacleUnion, TowerObstacle

_GEOD = Geod(ellps="WGS84")


def generate_obstacles(
    count: int,
    *,
    base_lon: float = 116.5,
    base_lat: float = 36.2,
    lon_step_deg: float = 0.001,
    lat_step_deg: float = 0.001,
) -> Iterator[ObstacleUnion]:
    side = max(1, math.ceil(math.sqrt(count)))
    for idx in range(count):
        row = idx // side
        col = idx % side
        lon = base_lon + col * lon_step_deg
        lat = base_lat + row * lat_step_deg

        if idx % 3 == 0:
            yield BuildingObstacle(
                obstacle_id=f"B{idx}",
                footprint=[
                    (lon, lat),
                    (lon + lon_step_deg * 0.35, lat),
                    (lon + lon_step_deg * 0.35, lat + lat_step_deg * 0.35),
                    (lon, lat + lat_step_deg * 0.35),
                ],
                base_elevation_m=0.0,
                height_m=25.0 + (idx % 120),
            )
        elif idx % 3 == 1:
            yield TowerObstacle(
                obstacle_id=f"T{idx}",
                center=(lon, lat),
                tower_height_m=40.0 + (idx % 90),
                base_elevation_m=0.0,
                buffer_radius_m=10.0 + (idx % 15),
            )
        else:
            yield MountainObstacle(
                obstacle_id=f"M{idx}",
                footprint=[
                    (lon, lat),
                    (lon + lon_step_deg * 0.55, lat),
                    (lon + lon_step_deg * 0.55, lat + lat_step_deg * 0.55),
                    (lon, lat + lat_step_deg * 0.55),
                ],
                z_min_m=0.0,
                z_max_m=80.0 + (idx % 220),
            )


def build_route(
    waypoint_count: int,
    *,
    start_lon: float = 117.0,
    start_lat: float = 36.7,
    lon_step_deg: float = 0.0009,
    lat_wobble_deg: float = 0.00025,
    altitude_m: float = 150.0,
) -> list[tuple[float, float, float]]:
    route: list[tuple[float, float, float]] = []
    for idx in range(waypoint_count):
        route.append(
            (
                start_lon + idx * lon_step_deg,
                start_lat + ((idx % 5) - 2) * lat_wobble_deg,
                altitude_m + (idx % 9) * 4.0,
            )
        )
    return route


def plane_elevation(lon, lat, *, west: float, south: float):
    return 120.0 + (lon - west) * 420.0 + (lat - south) * 260.0


def create_plane_dem_geotiff(
    path: str | Path,
    *,
    bounds: tuple[float, float, float, float] = (116.95, 36.65, 117.08, 36.78),
    resolution_m: float = 5.0,
) -> dict[str, object]:
    import numpy as np
    import rasterio
    from rasterio.transform import from_bounds

    west, south, east, north = bounds
    width_m = _GEOD.inv(west, south, east, south)[2]
    height_m = _GEOD.inv(west, south, west, north)[2]
    width = max(2, int(math.ceil(width_m / resolution_m)))
    height = max(2, int(math.ceil(height_m / resolution_m)))

    xs = np.linspace(west, east, width, dtype=np.float64)
    ys = np.linspace(north, south, height, dtype=np.float64)
    xx, yy = np.meshgrid(xs, ys)
    data = plane_elevation(xx, yy, west=west, south=south).astype(np.float32)

    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    transform = from_bounds(west, south, east, north, width, height)
    with rasterio.open(
        target,
        "w",
        driver="GTiff",
        width=width,
        height=height,
        count=1,
        dtype="float32",
        crs="EPSG:4326",
        transform=transform,
    ) as dataset:
        dataset.write(data, 1)

    return {
        "path": str(target),
        "bounds": bounds,
        "width": width,
        "height": height,
        "resolution_m": resolution_m,
    }
