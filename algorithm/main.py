"""
#21 障碍物冲突检测 — 完整演示
用法：.venv\\Scripts\\python.exe main.py
"""
import numpy as np

from obstacle_conflict import (
    Airspace3D,
    BuildingObstacle,
    DEMRaster,
    MountainObstacle,
    RuleEngineParams,
    RouteWaypoint,
    TowerObstacle,
    detect_obstacle_conflicts,
)


def _print_report(title: str, report) -> None:
    print(f"\n{'='*60}")
    print(f"场景: {title}")
    print(f"  has_conflict : {report.has_conflict}")
    print(f"  冲突条数     : {len(report.conflict_list)}")
    for item in report.conflict_list:
        lon, lat, alt = item.conflict_point
        print(
            f"  [{item.risk_level:6s}] {item.obstacle_type} ({item.obstacle_id}) "
            f"@({lon:.5f},{lat:.5f},{alt:.1f}m) — {item.conflict_type}"
        )
        print(f"           {item.description}")


# ── 场景1：航线穿越建筑物（R21.1） ─────────────────────────────────────────────
building = BuildingObstacle(
    obstacle_id="B001",
    footprint=[(117.000, 36.700), (117.001, 36.700), (117.001, 36.701), (117.000, 36.701)],
    base_elevation_m=0.0,
    height_m=50.0,
)
route_vs_building = [
    RouteWaypoint(lon=116.999, lat=36.7005, altitude_m=100.0),
    RouteWaypoint(lon=117.002, lat=36.7005, altitude_m=30.0),  # 降至 30m，穿越 50m 楼顶
]
_print_report("R21.1 建筑物穿越（HIGH）", detect_obstacle_conflicts(route_vs_building, [building], dem=None))


# ── 场景2：航线接近通信塔（净空余量 8m，MEDIUM） ────────────────────────────────
tower = TowerObstacle(
    obstacle_id="T001",
    center=(117.005, 36.700),
    tower_height_m=80.0,
    base_elevation_m=0.0,
    buffer_radius_m=30.0,
)
route_near_tower = [
    RouteWaypoint(lon=117.003, lat=36.700, altitude_m=88.0),
    RouteWaypoint(lon=117.007, lat=36.700, altitude_m=88.0),
]
_print_report("R21.1 通信塔近距离飞越（MEDIUM，净空 8m）", detect_obstacle_conflicts(route_near_tower, [tower], dem=None))


# ── 场景3：航线进入山脉（R21.1） ────────────────────────────────────────────────
mountain = MountainObstacle(
    obstacle_id="M001",
    footprint=[(116.990, 36.695), (117.010, 36.695), (117.010, 36.705), (116.990, 36.705)],
    z_min_m=0.0,
    z_max_m=300.0,
)
route_into_mountain = [
    RouteWaypoint(lon=116.985, lat=36.700, altitude_m=200.0),
    RouteWaypoint(lon=117.005, lat=36.700, altitude_m=200.0),
]
_print_report("R21.1 山脉冲突（HIGH）", detect_obstacle_conflicts(route_into_mountain, [mountain], dem=None))


# ── 场景4：DEM 离地高度不足（R21.2） ────────────────────────────────────────────
dem = DEMRaster(
    elevations_m=np.full((10, 10), 150.0, dtype=np.float64),
    bounds=(117.0, 36.70, 117.01, 36.71),
    resolution_m=5.0,
)
route_low_altitude = [
    RouteWaypoint(lon=117.001, lat=36.705, altitude_m=162.0),  # 162 < 150+20=170 → 低空
    RouteWaypoint(lon=117.009, lat=36.705, altitude_m=162.0),
]
_print_report(
    "R21.2 DEM 离地不足（safety_clearance=20m）",
    detect_obstacle_conflicts(route_low_altitude, [], dem, RuleEngineParams(safety_clearance_m=20.0)),
)


# ── 场景5：三维空域 vs 障碍物（圆形空域，R21.1） ────────────────────────────────
airspace = Airspace3D(
    kind="circle",
    floor_m=30.0,
    ceiling_m=120.0,
    center=(117.005, 36.700),
    radius_m=300.0,
)
_print_report(
    "R21.1 圆形空域与建筑物/塔冲突",
    detect_obstacle_conflicts([], [building, tower], dem=None, airspace=airspace),
)


# ── 场景6：无冲突（安全航线）──────────────────────────────────────────────────
safe_dem = DEMRaster(
    elevations_m=np.full((4, 4), 10.0, dtype=np.float64),
    bounds=(117.02, 36.72, 117.03, 36.73),
    resolution_m=5.0,
)
safe_route = [
    RouteWaypoint(lon=117.021, lat=36.725, altitude_m=500.0),
    RouteWaypoint(lon=117.029, lat=36.725, altitude_m=500.0),
]
_print_report(
    "安全航线（高度充足，远离所有障碍物）",
    detect_obstacle_conflicts(safe_route, [building, tower, mountain], safe_dem, RuleEngineParams()),
)


# ── 场景7：多类型障碍物 + DEM 综合 ──────────────────────────────────────────────
combined_route = [
    RouteWaypoint(lon=116.999, lat=36.700, altitude_m=35.0),
    RouteWaypoint(lon=117.006, lat=36.700, altitude_m=35.0),
]
_print_report(
    "综合场景（建筑物 + 通信塔 + DEM，多类型同时检测）",
    detect_obstacle_conflicts(combined_route, [building, tower], dem, RuleEngineParams()),
)
