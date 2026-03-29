from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import httpx

from data.acceptance_assets import build_route, create_plane_dem_geotiff, generate_obstacles, plane_elevation
from data.data_manager import ObstacleDataManager
from obstacle_conflict import GeoTIFFDEM, ObstacleConflictDetector, RouteWaypoint, detect_obstacle_conflicts
from obstacle_conflict.sqlite_store import SqliteObstacleStore, read_metadata, write_obstacles_to_sqlite


def p95_ms(samples: list[float]) -> float:
    if not samples:
        return 0.0
    ordered = sorted(samples)
    index = max(0, math.ceil(len(ordered) * 0.95) - 1)
    return ordered[index] * 1000.0


def ensure_assets(output_dir: Path, obstacle_count: int) -> tuple[Path, Path]:
    from scripts.generate_acceptance_data import build_assets

    meta = build_assets(output_dir, obstacle_count, force=False)
    return Path(meta["obstacles"]["path"]), Path(meta["dem"]["path"])


def kpi_1_and_2(db_path: Path, dem_path: Path) -> dict[str, object]:
    detector = ObstacleConflictDetector.from_sqlite(str(db_path))
    dem = GeoTIFFDEM(dem_path)
    route = [RouteWaypoint(lon=lon, lat=lat, altitude_m=alt) for lon, lat, alt in build_route(50)]

    for _ in range(5):
        detector.detect(route, dem=dem)

    timings: list[float] = []
    for _ in range(40):
        started = time.perf_counter()
        detector.detect(route, dem=dem)
        timings.append(time.perf_counter() - started)

    meta = read_metadata(db_path)
    store = SqliteObstacleStore(db_path)
    bounds = (
        min(wp.lon for wp in route),
        min(wp.lat for wp in route),
        max(wp.lon for wp in route),
        max(wp.lat for wp in route),
    )
    query_plan = " || ".join(store.explain_query_plan(bounds))

    return {
        "p95_ms": p95_ms(timings),
        "row_count": int(meta["row_count"]),
        "query_plan": query_plan,
        "pass_kpi_1": p95_ms(timings) <= 300.0,
        "pass_kpi_2": int(meta["row_count"]) >= 1_000_000 and "obstacle_rtree" in query_plan,
    }


def kpi_3() -> dict[str, object]:
    rng = random.Random(42)
    with tempfile.TemporaryDirectory() as tmpdir:
        db_path = Path(tmpdir) / "diff.sqlite3"
        obstacles = list(generate_obstacles(500, base_lon=116.98, base_lat=36.68, lon_step_deg=0.0005, lat_step_deg=0.0005))
        write_obstacles_to_sqlite(db_path, obstacles, version="diff-v1")
        sql_detector = ObstacleConflictDetector.from_sqlite(str(db_path))

        failures: list[dict[str, object]] = []
        for idx in range(120):
            waypoints = []
            lon = 116.99 + rng.random() * 0.02
            lat = 36.69 + rng.random() * 0.02
            for wp_idx in range(4):
                waypoints.append(
                    RouteWaypoint(
                        lon=lon + wp_idx * 0.0008,
                        lat=lat + ((wp_idx % 3) - 1) * 0.00025,
                        altitude_m=40.0 + rng.random() * 180.0,
                    )
                )

            ref_report = detect_obstacle_conflicts(waypoints, obstacles, dem=None)
            sql_report = sql_detector.detect(waypoints, dem=None)
            ref_ids = {item.obstacle_id for item in ref_report.conflict_list if item.obstacle_id != "DEM"}
            sql_ids = {item.obstacle_id for item in sql_report.conflict_list if item.obstacle_id != "DEM"}
            if not ref_ids.issubset(sql_ids):
                failures.append(
                    {
                        "case": idx,
                        "missing": sorted(ref_ids - sql_ids),
                    }
                )

        return {
            "cases": 120,
            "failures": failures,
            "pass_kpi_3": len(failures) == 0,
        }


def kpi_4() -> dict[str, object]:
    rng = random.Random(7)
    with tempfile.TemporaryDirectory() as tmpdir:
        dem_path = Path(tmpdir) / "plane.tif"
        dem_meta = create_plane_dem_geotiff(dem_path)
        west, south, east, north = dem_meta["bounds"]
        dem = GeoTIFFDEM(dem_path)
        errors: list[float] = []
        for _ in range(250):
            lon = west + (east - west) * rng.random()
            lat = south + (north - south) * rng.random()
            expected = plane_elevation(lon, lat, west=west, south=south)
            actual = dem.sample(lon, lat)
            errors.append(abs(actual - expected))

        return {
            "max_abs_error_m": max(errors),
            "pass_kpi_4": max(errors) <= 1.0,
        }


def kpi_5() -> dict[str, object]:
    with tempfile.TemporaryDirectory() as tmpdir:
        db_path = Path(tmpdir) / "reload.sqlite3"
        dem_path = Path(tmpdir) / "reload_dem.tif"
        create_plane_dem_geotiff(dem_path)
        write_obstacles_to_sqlite(db_path, generate_obstacles(10), version="reload-v1")

        manager = ObstacleDataManager(str(db_path), dem_path=str(dem_path), check_interval=1)
        manager.start_auto_reload()
        try:
            started = time.perf_counter()
            write_obstacles_to_sqlite(db_path, generate_obstacles(12), version="reload-v2")
            deadline = time.perf_counter() + 10.0
            while time.perf_counter() < deadline:
                if manager.status()["version"] == "reload-v2":
                    elapsed = time.perf_counter() - started
                    return {
                        "effective_seconds": elapsed,
                        "pass_kpi_5": elapsed <= 600.0,
                    }
                time.sleep(0.2)
            return {"effective_seconds": None, "pass_kpi_5": False}
        finally:
            manager.stop_auto_reload()


async def _run_qps_load(base_url: str, duration_sec: int, concurrency: int) -> float:
    payload = {
        "waypoints": [
            {"lon": lon, "lat": lat, "altitude_m": alt}
            for lon, lat, alt in build_route(25)
        ]
    }
    deadline = time.perf_counter() + duration_sec

    async def worker() -> int:
        count = 0
        async with httpx.AsyncClient(base_url=base_url, timeout=10.0) as client:
            while time.perf_counter() < deadline:
                response = await client.post("/api/v1/detect", json=payload)
                response.raise_for_status()
                count += 1
        return count

    counts = await asyncio.gather(*[worker() for _ in range(concurrency)])
    return sum(counts) / duration_sec


def kpi_6(db_path: Path, dem_path: Path, duration_sec: int) -> dict[str, object]:
    cpu_count = os.cpu_count() or 1
    if cpu_count < 4:
        return {
            "baseline_cpu_count": cpu_count,
            "skipped": True,
            "pass_kpi_6": False,
            "reason": "CPU baseline below 4 vCPU; KPI-6 not asserted.",
        }

    env = os.environ.copy()
    env["OBSTACLE_DB_PATH"] = str(db_path)
    env["DEM_PATH"] = str(dem_path)
    env["RELOAD_INTERVAL_SEC"] = "60"

    server = subprocess.Popen(
        [sys.executable, "-m", "uvicorn", "api.server:app", "--workers", "4", "--host", "127.0.0.1", "--port", "8000"],
        cwd=ROOT,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    try:
        deadline = time.perf_counter() + 30.0
        while time.perf_counter() < deadline:
            try:
                response = httpx.get("http://127.0.0.1:8000/health", timeout=1.0)
                if response.status_code == 200:
                    break
            except Exception:
                time.sleep(0.5)
        else:
            output = ""
            if server.stdout is not None:
                output = server.stdout.read()
            return {
                "skipped": False,
                "pass_kpi_6": False,
                "reason": f"uvicorn startup failed: {output[:500]}",
            }

        throughput = asyncio.run(_run_qps_load("http://127.0.0.1:8000", duration_sec=duration_sec, concurrency=24))
        return {
            "baseline_cpu_count": cpu_count,
            "throughput_qps": throughput,
            "skipped": False,
            "pass_kpi_6": throughput >= 80.0,
        }
    finally:
        server.terminate()
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            server.kill()


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify R21 KPI acceptance requirements.")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "generated")
    parser.add_argument("--obstacle-count", type=int, default=1_000_000)
    parser.add_argument("--qps-duration", type=int, default=60)
    args = parser.parse_args()

    db_path, dem_path = ensure_assets(args.output_dir, args.obstacle_count)
    results = {
        "kpi_1_2": kpi_1_and_2(db_path, dem_path),
        "kpi_3": kpi_3(),
        "kpi_4": kpi_4(),
        "kpi_5": kpi_5(),
        "kpi_6": kpi_6(db_path, dem_path, args.qps_duration),
    }

    print(json.dumps(results, ensure_ascii=False, indent=2))

    all_passed = (
        results["kpi_1_2"]["pass_kpi_1"]
        and results["kpi_1_2"]["pass_kpi_2"]
        and results["kpi_3"]["pass_kpi_3"]
        and results["kpi_4"]["pass_kpi_4"]
        and results["kpi_5"]["pass_kpi_5"]
        and (results["kpi_6"]["pass_kpi_6"] or results["kpi_6"].get("skipped", False))
    )
    return 0 if all_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
