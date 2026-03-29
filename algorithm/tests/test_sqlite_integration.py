import tempfile
import time
from pathlib import Path

from data.acceptance_assets import create_plane_dem_geotiff, generate_obstacles, plane_elevation
from data.data_manager import ObstacleDataManager
from obstacle_conflict import GeoTIFFDEM, ObstacleConflictDetector, RouteWaypoint, detect_obstacle_conflicts
from obstacle_conflict.sqlite_store import SqliteObstacleStore, write_obstacles_to_sqlite


def test_sqlite_detector_matches_in_memory():
    obstacles = list(generate_obstacles(120, base_lon=116.99, base_lat=36.69, lon_step_deg=0.0005, lat_step_deg=0.0005))
    with tempfile.TemporaryDirectory() as tmpdir:
        db_path = Path(tmpdir) / "obstacles.sqlite3"
        write_obstacles_to_sqlite(db_path, obstacles, version="test-v1")

        memory_detector = ObstacleConflictDetector(obstacles, ref_lon=117.0, ref_lat=36.7)
        sqlite_detector = ObstacleConflictDetector.from_sqlite(str(db_path))
        route = [
            RouteWaypoint(lon=116.991, lat=36.691, altitude_m=60.0),
            RouteWaypoint(lon=116.996, lat=36.693, altitude_m=45.0),
            RouteWaypoint(lon=117.000, lat=36.694, altitude_m=35.0),
        ]

        ref_report = memory_detector.detect(route, dem=None)
        sqlite_report = sqlite_detector.detect(route, dem=None)
        ref_ids = {item.obstacle_id for item in ref_report.conflict_list if item.obstacle_id != "DEM"}
        sqlite_ids = {item.obstacle_id for item in sqlite_report.conflict_list if item.obstacle_id != "DEM"}
        assert ref_ids.issubset(sqlite_ids)


def test_geotiff_dem_matches_plane_function():
    with tempfile.TemporaryDirectory() as tmpdir:
        dem_path = Path(tmpdir) / "plane.tif"
        meta = create_plane_dem_geotiff(dem_path, bounds=(117.0, 36.7, 117.01, 36.71))
        dem = GeoTIFFDEM(dem_path)
        west, south, east, north = meta["bounds"]
        lon = (west + east) / 2
        lat = (south + north) / 2
        expected = plane_elevation(lon, lat, west=west, south=south)
        actual = dem.sample(lon, lat)
        assert abs(actual - expected) <= 1.0


def test_sqlite_query_plan_mentions_rtree():
    with tempfile.TemporaryDirectory() as tmpdir:
        db_path = Path(tmpdir) / "plan.sqlite3"
        write_obstacles_to_sqlite(db_path, generate_obstacles(30), version="plan-v1")
        store = SqliteObstacleStore(db_path)
        plan = " ".join(store.explain_query_plan((116.5, 36.2, 116.6, 36.3)))
        assert "obstacle_rtree" in plan


def test_sqlite_hot_reload_uses_version_metadata():
    with tempfile.TemporaryDirectory() as tmpdir:
        db_path = Path(tmpdir) / "reload.sqlite3"
        dem_path = Path(tmpdir) / "reload.tif"
        create_plane_dem_geotiff(dem_path)
        write_obstacles_to_sqlite(db_path, generate_obstacles(10), version="v1")

        manager = ObstacleDataManager(str(db_path), dem_path=str(dem_path), check_interval=1)
        manager.start_auto_reload()
        try:
            write_obstacles_to_sqlite(db_path, generate_obstacles(12), version="v2")
            deadline = time.time() + 5.0
            while time.time() < deadline:
                if manager.status()["version"] == "v2":
                    break
                time.sleep(0.2)
            assert manager.status()["version"] == "v2"
        finally:
            manager.stop_auto_reload()
