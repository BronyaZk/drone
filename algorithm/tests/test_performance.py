import numpy as np
import pytest

from obstacle_conflict import (
    BuildingObstacle,
    DEMRaster,
    MountainObstacle,
    ObstacleConflictDetector,
    RuleEngineParams,
    RouteWaypoint,
    TowerObstacle,
)


def generate_obstacles(count: int, base_lon=117.0, base_lat=36.7):
    obstacles = []
    for i in range(count):
        lon_offset = (i % 100) * 0.001
        lat_offset = (i // 100) * 0.001
        if i % 3 == 0:
            obstacles.append(
                BuildingObstacle(
                    obstacle_id=f"B{i}",
                    footprint=[
                        (base_lon + lon_offset, base_lat + lat_offset),
                        (base_lon + lon_offset + 0.0005, base_lat + lat_offset),
                        (base_lon + lon_offset + 0.0005, base_lat + lat_offset + 0.0005),
                        (base_lon + lon_offset, base_lat + lat_offset + 0.0005),
                    ],
                    base_elevation_m=0.0,
                    height_m=30.0 + (i % 50),
                )
            )
        elif i % 3 == 1:
            obstacles.append(
                TowerObstacle(
                    obstacle_id=f"T{i}",
                    center=(base_lon + lon_offset, base_lat + lat_offset),
                    tower_height_m=50.0 + (i % 30),
                    base_elevation_m=0.0,
                    buffer_radius_m=20.0,
                )
            )
        else:
            obstacles.append(
                MountainObstacle(
                    obstacle_id=f"M{i}",
                    footprint=[
                        (base_lon + lon_offset, base_lat + lat_offset),
                        (base_lon + lon_offset + 0.001, base_lat + lat_offset),
                        (base_lon + lon_offset + 0.001, base_lat + lat_offset + 0.001),
                        (base_lon + lon_offset, base_lat + lat_offset + 0.001),
                    ],
                    z_min_m=0.0,
                    z_max_m=100.0 + (i % 100),
                )
            )
    return obstacles


def generate_route(waypoint_count: int, base_lon=117.05, base_lat=36.75):
    waypoints = []
    for i in range(waypoint_count):
        lon = base_lon + i * 0.001
        lat = base_lat + (i % 5) * 0.0005
        alt = 150.0 + (i % 10) * 5.0
        waypoints.append(RouteWaypoint(lon=lon, lat=lat, altitude_m=alt))
    return waypoints


@pytest.fixture(scope="module")
def detector_100():
    obstacles = generate_obstacles(100)
    return ObstacleConflictDetector(obstacles, ref_lon=117.0, ref_lat=36.7)


@pytest.fixture(scope="module")
def detector_1k():
    obstacles = generate_obstacles(1000)
    return ObstacleConflictDetector(obstacles, ref_lon=117.0, ref_lat=36.7)


@pytest.fixture(scope="module")
def detector_10k():
    obstacles = generate_obstacles(10000)
    return ObstacleConflictDetector(obstacles, ref_lon=117.0, ref_lat=36.7)


@pytest.fixture(scope="module")
def dem_sample():
    return DEMRaster(
        elevations_m=np.full((50, 50), 10.0, dtype=np.float64),
        bounds=(117.0, 36.7, 117.1, 36.8),
        resolution_m=5.0,
    )


def test_benchmark_10_waypoints_100_obstacles(benchmark, detector_100, dem_sample):
    route = generate_route(10)
    params = RuleEngineParams()
    result = benchmark(detector_100.detect, route, dem_sample, None, params)
    assert result is not None


def test_benchmark_25_waypoints_1k_obstacles(benchmark, detector_1k, dem_sample):
    route = generate_route(25)
    params = RuleEngineParams()
    result = benchmark(detector_1k.detect, route, dem_sample, None, params)
    assert result is not None


def test_benchmark_50_waypoints_1k_obstacles(benchmark, detector_1k, dem_sample):
    route = generate_route(50)
    params = RuleEngineParams()
    result = benchmark(detector_1k.detect, route, dem_sample, None, params)
    assert result is not None


def test_benchmark_50_waypoints_10k_obstacles(benchmark, detector_10k, dem_sample):
    route = generate_route(50)
    params = RuleEngineParams()
    result = benchmark(detector_10k.detect, route, dem_sample, None, params)
    assert result is not None
