import numpy as np
import pytest

from obstacle_conflict.config import RuleEngineParams, RiskThresholds
from obstacle_conflict.detector import detect_obstacle_conflicts
from obstacle_conflict.models import (
    Airspace3D,
    BuildingObstacle,
    DEMRaster,
    MountainObstacle,
    RouteWaypoint,
    TowerObstacle,
)


def test_building_penetration_high_risk():
    # 楼高 30m（base=50m，顶=80m），航线终点降至 40m → 深入楼内，clearance < 0 → HIGH
    b = BuildingObstacle(
        obstacle_id="B1",
        footprint=[(117.0, 36.7), (117.001, 36.7), (117.001, 36.701), (117.0, 36.701)],
        base_elevation_m=50.0,
        height_m=30.0,
    )
    wps = [
        RouteWaypoint(lon=117.0002, lat=36.70005, altitude_m=100.0),
        RouteWaypoint(lon=117.0002, lat=36.70095, altitude_m=40.0),
    ]
    rep = detect_obstacle_conflicts(wps, [b], dem=None)
    assert rep.has_conflict
    conflict = next((x for x in rep.conflict_list if x.obstacle_id == "B1"), None)
    assert conflict is not None, "应检测到 B1 冲突"
    assert conflict.conflict_type == "OBSTACLE_PENETRATION"
    assert conflict.risk_level == "HIGH", f"穿入楼内净空余量为负，应为 HIGH，实际: {conflict.risk_level}"


def test_dem_altitude_too_low():
    # ground=100m, safety=20m → floor=120m; aircraft at 115m → shortfall=5m → MEDIUM
    dem = DEMRaster(
        elevations_m=np.full((4, 4), 100.0, dtype=np.float64),
        bounds=(117.0, 36.7, 117.002, 36.702),
        resolution_m=5.0,
    )
    wps = [
        RouteWaypoint(lon=117.0005, lat=36.701, altitude_m=115.0),
        RouteWaypoint(lon=117.001, lat=36.701, altitude_m=115.0),
    ]
    params = RuleEngineParams(safety_clearance_m=20.0, sampling_interval_m=50.0)
    rep = detect_obstacle_conflicts(wps, [], dem, params)
    assert rep.has_conflict
    conflict = next((x for x in rep.conflict_list if x.conflict_type == "ALTITUDE_TOO_LOW"), None)
    assert conflict is not None
    assert conflict.risk_level == "MEDIUM", (
        f"shortfall=5m 应为 MEDIUM（5 ≤ shortfall < 20），实际: {conflict.risk_level}"
    )


def test_conflict_list_sorted_by_risk():
    dem = DEMRaster(
        elevations_m=np.full((4, 4), 10.0, dtype=np.float64),
        bounds=(117.0, 36.7, 117.002, 36.702),
        resolution_m=5.0,
    )
    b = BuildingObstacle(
        obstacle_id="B2",
        footprint=[(117.0005, 36.7005), (117.0015, 36.7005), (117.0015, 36.7015), (117.0005, 36.7015)],
        base_elevation_m=0.0,
        height_m=30.0,
    )
    wps = [
        RouteWaypoint(lon=117.0006, lat=36.7006, altitude_m=25.0),
        RouteWaypoint(lon=117.0014, lat=36.7014, altitude_m=25.0),
    ]
    rep = detect_obstacle_conflicts(wps, [b], dem, RuleEngineParams())
    assert rep.has_conflict
    order = {"HIGH": 0, "MEDIUM": 1, "LOW": 2}
    risks = [order[x.risk_level] for x in rep.conflict_list]
    assert risks == sorted(risks)


# ── R21.1: 通信塔冲突 ──────────────────────────────────────────────────────────

def test_tower_conflict():
    """R21.1: 航线穿越通信塔缓冲圆柱，应检测到 OBSTACLE_PENETRATION。
    塔高 50m，飞行高度 40m（低于顶 10m）→ clearance = -10m → HIGH。"""
    tower = TowerObstacle(
        obstacle_id="T1",
        center=(117.001, 36.701),
        tower_height_m=50.0,
        base_elevation_m=0.0,
        buffer_radius_m=20.0,
    )
    # 航线经过塔中心，飞行高度 40m（低于塔顶 50m）
    wps = [
        RouteWaypoint(lon=117.0, lat=36.701, altitude_m=40.0),
        RouteWaypoint(lon=117.002, lat=36.701, altitude_m=40.0),
    ]
    rep = detect_obstacle_conflicts(wps, [tower], dem=None)
    assert rep.has_conflict
    conflict = next(
        (x for x in rep.conflict_list if x.obstacle_id == "T1" and x.obstacle_type == "通信塔"),
        None
    )
    assert conflict is not None, "应检测到通信塔 T1 冲突"
    assert conflict.conflict_type == "OBSTACLE_PENETRATION"
    assert conflict.risk_level == "HIGH", (
        f"飞行高度 40m < 塔顶 50m，clearance 为负，应为 HIGH，实际: {conflict.risk_level}"
    )


# ── R21.1: 山脉冲突 ────────────────────────────────────────────────────────────

def test_mountain_conflict():
    """R21.1: 航线飞入山脉多边形且高度低于山脉 z_max，应检测到冲突。
    山顶 100m，飞行高度 80m → clearance = -20m → HIGH。"""
    mountain = MountainObstacle(
        obstacle_id="M1",
        footprint=[
            (116.990, 36.695),
            (117.005, 36.695),
            (117.005, 36.705),
            (116.990, 36.705),
        ],
        z_min_m=0.0,
        z_max_m=100.0,
    )
    # 航线从山外进入山体，飞行高度 80m < 山顶 100m
    wps = [
        RouteWaypoint(lon=116.985, lat=36.700, altitude_m=80.0),
        RouteWaypoint(lon=117.003, lat=36.700, altitude_m=80.0),
    ]
    rep = detect_obstacle_conflicts(wps, [mountain], dem=None)
    assert rep.has_conflict
    conflict = next(
        (x for x in rep.conflict_list if x.obstacle_id == "M1" and x.obstacle_type == "山脉"),
        None
    )
    assert conflict is not None, "应检测到山脉 M1 冲突"
    assert conflict.conflict_type == "OBSTACLE_PENETRATION"
    assert conflict.risk_level == "HIGH", (
        f"飞行高度 80m < 山顶 100m，clearance 为负，应为 HIGH，实际: {conflict.risk_level}"
    )


# ── R21.1: 风险等级分级 ────────────────────────────────────────────────────────

@pytest.mark.parametrize("alt_m, expected_risk", [
    (29.0, "HIGH"),    # 穿入建筑物（alt < 建筑顶 30m）→ HIGH
    (32.0, "HIGH"),    # 净空余量 2m < 5m → HIGH
    (38.0, "MEDIUM"),  # 净空余量 8m，5 ≤ 8 < 20 → MEDIUM
])
def test_building_risk_levels(alt_m, expected_risk):
    """R21.1: 净空余量阈值: <5m→HIGH, 5-20m→MEDIUM, >20m→LOW。"""
    b = BuildingObstacle(
        obstacle_id="B_RISK",
        footprint=[(117.0, 36.70), (117.001, 36.70), (117.001, 36.701), (117.0, 36.701)],
        base_elevation_m=0.0,
        height_m=30.0,
    )
    wps = [
        RouteWaypoint(lon=117.0002, lat=36.7001, altitude_m=alt_m),
        RouteWaypoint(lon=117.0002, lat=36.7009, altitude_m=alt_m),
    ]
    rep = detect_obstacle_conflicts(wps, [b], dem=None)
    assert rep.has_conflict
    assert any(x.obstacle_id == "B_RISK" and x.risk_level == expected_risk for x in rep.conflict_list), \
        f"期望 {expected_risk}，实际: {[x.risk_level for x in rep.conflict_list]}"


def test_building_safe_clearance():
    """净空余量 ≥ 20m 时不应产生建筑物冲突（飞行高度充足）。"""
    b = BuildingObstacle(
        obstacle_id="B_SAFE2",
        footprint=[(117.0, 36.70), (117.001, 36.70), (117.001, 36.701), (117.0, 36.701)],
        base_elevation_m=0.0,
        height_m=30.0,
    )
    # 净空余量 = 55 - 30 = 25m > 20m → 安全，不报冲突
    wps = [
        RouteWaypoint(lon=117.0002, lat=36.7001, altitude_m=55.0),
        RouteWaypoint(lon=117.0002, lat=36.7009, altitude_m=55.0),
    ]
    rep = detect_obstacle_conflicts(wps, [b], dem=None)
    assert not rep.has_conflict


# ── R21.1: 空域与障碍物冲突（圆形空域）────────────────────────────────────────

def test_airspace_circle_conflict():
    """R21.1: 圆形三维空域与建筑物高度区间重叠，应检测到空域-障碍物冲突。"""
    building = BuildingObstacle(
        obstacle_id="B_AS",
        footprint=[(117.000, 36.700), (117.001, 36.700), (117.001, 36.701), (117.000, 36.701)],
        base_elevation_m=0.0,
        height_m=80.0,
    )
    airspace = Airspace3D(
        kind="circle",
        floor_m=50.0,
        ceiling_m=150.0,
        center=(117.0005, 36.7005),
        radius_m=200.0,
    )
    rep = detect_obstacle_conflicts([], [building], dem=None, airspace=airspace)
    assert rep.has_conflict
    assert any(x.obstacle_id == "B_AS" for x in rep.conflict_list)


# ── R21.1: 空域与障碍物冲突（多边形空域）──────────────────────────────────────

def test_airspace_polygon_conflict():
    """R21.1: 多边形三维空域与通信塔高度区间重叠，应检测到冲突。"""
    tower = TowerObstacle(
        obstacle_id="T_AS",
        center=(117.001, 36.701),
        tower_height_m=60.0,
        base_elevation_m=0.0,
        buffer_radius_m=10.0,
    )
    airspace = Airspace3D(
        kind="polygon",
        floor_m=40.0,
        ceiling_m=100.0,
        polygon=[
            (116.999, 36.700),
            (117.003, 36.700),
            (117.003, 36.702),
            (116.999, 36.702),
        ],
    )
    rep = detect_obstacle_conflicts([], [tower], dem=None, airspace=airspace)
    assert rep.has_conflict
    assert any(x.obstacle_id == "T_AS" for x in rep.conflict_list)


# ── 无冲突 ─────────────────────────────────────────────────────────────────────

def test_no_conflict():
    """航线远离障碍物且高度充足时，不应产生任何冲突。"""
    b = BuildingObstacle(
        obstacle_id="B_SAFE",
        footprint=[(117.0, 36.7), (117.001, 36.7), (117.001, 36.701), (117.0, 36.701)],
        base_elevation_m=0.0,
        height_m=30.0,
    )
    dem = DEMRaster(
        elevations_m=np.full((4, 4), 50.0, dtype=np.float64),
        bounds=(117.01, 36.71, 117.02, 36.72),
        resolution_m=5.0,
    )
    # 航线在另一区域，飞行高度 500m，远高于地面 50m + 安全余量 20m
    wps = [
        RouteWaypoint(lon=117.012, lat=36.712, altitude_m=500.0),
        RouteWaypoint(lon=117.018, lat=36.718, altitude_m=500.0),
    ]
    rep = detect_obstacle_conflicts(wps, [b], dem, RuleEngineParams())
    assert not rep.has_conflict
    assert rep.conflict_list == []


# ── R21.3: 多类型障碍物同时检测 ───────────────────────────────────────────────

def test_multi_type_obstacles():
    """R21.1 + R21.2: 同一航线上同时存在建筑物、通信塔、DEM 低空冲突，均应检出。"""
    building = BuildingObstacle(
        obstacle_id="B_MULTI",
        footprint=[(117.001, 36.699), (117.002, 36.699), (117.002, 36.701), (117.001, 36.701)],
        base_elevation_m=0.0,
        height_m=50.0,
    )
    tower = TowerObstacle(
        obstacle_id="T_MULTI",
        center=(117.003, 36.700),
        tower_height_m=60.0,
        base_elevation_m=0.0,
        buffer_radius_m=15.0,
    )
    dem = DEMRaster(
        elevations_m=np.full((10, 20), 30.0, dtype=np.float64),
        bounds=(117.0, 36.698, 117.005, 36.702),
        resolution_m=5.0,
    )
    # 飞行高度 35m：低于建筑/塔顶，也低于地面 30m + 安全余量 20m = 50m
    wps = [
        RouteWaypoint(lon=117.0005, lat=36.700, altitude_m=35.0),
        RouteWaypoint(lon=117.0035, lat=36.700, altitude_m=35.0),
    ]
    rep = detect_obstacle_conflicts(wps, [building, tower], dem, RuleEngineParams())
    assert rep.has_conflict
    ids = {x.obstacle_id for x in rep.conflict_list}
    assert "B_MULTI" in ids
    assert "T_MULTI" in ids
    assert any(x.obstacle_type == "地形" for x in rep.conflict_list)


# ── R21.2: DEM 多处低空告警各自独立上报 ───────────────────────────────────────

def test_dem_multiple_conflict_points():
    """R21.2: 同一航线有多处低空点，每处应各自出现在 conflict_list 中（不折叠）。"""
    # 平坦地形 200m，安全余量 20m，飞行高度 210m（刚好超过但不足）
    dem = DEMRaster(
        elevations_m=np.full((6, 20), 200.0, dtype=np.float64),
        bounds=(117.0, 36.700, 117.01, 36.703),
        resolution_m=5.0,
    )
    # 长航线（约 890m），步长 50m → 约 18 个采样点，每点都触发低空
    wps = [
        RouteWaypoint(lon=117.0, lat=36.701, altitude_m=215.0),
        RouteWaypoint(lon=117.008, lat=36.701, altitude_m=215.0),
    ]
    params = RuleEngineParams(safety_clearance_m=20.0, sampling_interval_m=50.0)
    rep = detect_obstacle_conflicts(wps, [], dem, params)
    assert rep.has_conflict
    terrain_items = [x for x in rep.conflict_list if x.obstacle_type == "地形"]
    # 应有多条地形告警，而非被折叠为一条
    assert len(terrain_items) > 1, f"期望多条地形告警，实际仅 {len(terrain_items)} 条"


# ── R21.2: 可配置参数验证 ──────────────────────────────────────────────────────

def test_configurable_safety_clearance():
    """R21.2: safety_clearance_m 可配置，不同值产生不同检测结果。"""
    dem = DEMRaster(
        elevations_m=np.full((4, 4), 100.0, dtype=np.float64),
        bounds=(117.0, 36.70, 117.002, 36.702),
        resolution_m=5.0,
    )
    wps = [
        RouteWaypoint(lon=117.0005, lat=36.701, altitude_m=112.0),
        RouteWaypoint(lon=117.001, lat=36.701, altitude_m=112.0),
    ]
    # 安全余量 10m：需要 110m，实际 112m → 无冲突
    rep_safe = detect_obstacle_conflicts(wps, [], dem, RuleEngineParams(safety_clearance_m=10.0))
    assert not rep_safe.has_conflict

    # 安全余量 20m：需要 120m，实际 112m → 有冲突
    rep_risk = detect_obstacle_conflicts(wps, [], dem, RuleEngineParams(safety_clearance_m=20.0))
    assert rep_risk.has_conflict


# ── R21.1: 净空余量边界值 ──────────────────────────────────────────────────────

@pytest.mark.parametrize("clearance_m, expected_risk, expect_conflict", [
    # 穿入障碍物（负净空）→ HIGH
    (-1.0, "HIGH", True),
    # 刚好低于 HIGH 阈值（5m）→ HIGH
    (4.9, "HIGH", True),
    # 恰好在 HIGH/MEDIUM 边界（5.0m = high_below_m）→ MEDIUM（NOT < 5，归 MEDIUM）
    (5.0, "MEDIUM", True),
    # 稍高于边界 → MEDIUM
    (5.1, "MEDIUM", True),
    # 刚好低于 MEDIUM 阈值（20m）→ MEDIUM
    (19.9, "MEDIUM", True),
    # 恰好在 MEDIUM/LOW 边界（20.0m = medium_below_m）→ LOW（NOT < 20，归 LOW）
    (20.0, "LOW", True),
    # 稍超过 MEDIUM 阈值 → 超出 effective_z_hi，不触发
    (20.1, None, False),
])
def test_obstacle_clearance_boundary_values(clearance_m, expected_risk, expect_conflict):
    """R21.1: 净空余量边界值精确验证，确保 classify_clearance 在边界处行为正确。
    建筑物顶 = 30m，飞行高度 = 30 + clearance_m。"""
    b = BuildingObstacle(
        obstacle_id="B_BOUNDARY",
        footprint=[(117.0, 36.700), (117.001, 36.700), (117.001, 36.701), (117.0, 36.701)],
        base_elevation_m=0.0,
        height_m=30.0,
    )
    alt = 30.0 + clearance_m
    wps = [
        RouteWaypoint(lon=117.0002, lat=36.7001, altitude_m=alt),
        RouteWaypoint(lon=117.0002, lat=36.7009, altitude_m=alt),
    ]
    rep = detect_obstacle_conflicts(wps, [b], dem=None)
    if not expect_conflict:
        assert not rep.has_conflict, (
            f"clearance={clearance_m}m，高度={alt}m 应无冲突，实际有冲突: "
            f"{[x.risk_level for x in rep.conflict_list]}"
        )
    else:
        assert rep.has_conflict, f"clearance={clearance_m}m 应有冲突"
        conflict = next((x for x in rep.conflict_list if x.obstacle_id == "B_BOUNDARY"), None)
        assert conflict is not None
        assert conflict.risk_level == expected_risk, (
            f"clearance={clearance_m}m 期望 {expected_risk}，实际: {conflict.risk_level}"
        )


# ── R21.2: DEM 风险等级边界值 ──────────────────────────────────────────────────

@pytest.mark.parametrize("shortfall_m, expected_risk", [
    # shortfall < high_below_m(5) → LOW
    (0.1, "LOW"),
    (4.9, "LOW"),
    # shortfall = high_below_m(5.0) → MEDIUM（NOT < 5，但 >= 5 → MEDIUM）
    (5.0, "MEDIUM"),
    (5.1, "MEDIUM"),
    (19.9, "MEDIUM"),
    # shortfall = medium_below_m(20.0) → HIGH
    (20.0, "HIGH"),
    (25.0, "HIGH"),
])
def test_dem_risk_level_boundaries(shortfall_m, expected_risk):
    """R21.2: DEM 风险等级边界值。
    shortfall < 5m → LOW；5 ≤ shortfall < 20m → MEDIUM；≥ 20m → HIGH。
    注：DEM 的 shortfall 阈值与障碍物 clearance 阈值使用相同数值但方向相反。"""
    # ground=100m, safety=20m → floor=120m; aircraft at 120 - shortfall_m
    dem = DEMRaster(
        elevations_m=np.full((4, 4), 100.0, dtype=np.float64),
        bounds=(117.0, 36.70, 117.002, 36.702),
        resolution_m=5.0,
    )
    alt = 120.0 - shortfall_m
    wps = [
        RouteWaypoint(lon=117.0005, lat=36.701, altitude_m=alt),
        RouteWaypoint(lon=117.001, lat=36.701, altitude_m=alt),
    ]
    params = RuleEngineParams(safety_clearance_m=20.0, sampling_interval_m=50.0)
    rep = detect_obstacle_conflicts(wps, [], dem, params)
    assert rep.has_conflict, f"shortfall={shortfall_m}m 应触发 ALTITUDE_TOO_LOW"
    terrain = next((x for x in rep.conflict_list if x.conflict_type == "ALTITUDE_TOO_LOW"), None)
    assert terrain is not None
    assert terrain.risk_level == expected_risk, (
        f"shortfall={shortfall_m}m 期望 {expected_risk}，实际: {terrain.risk_level}"
    )


# ── R21.1: 通信塔负测试（路线在缓冲区外）────────────────────────────────────────

def test_tower_no_conflict_outside_buffer():
    """R21.1: 航线与通信塔水平距离超过缓冲半径，不应产生冲突。"""
    tower = TowerObstacle(
        obstacle_id="T_NEG",
        center=(117.001, 36.701),
        tower_height_m=80.0,
        base_elevation_m=0.0,
        buffer_radius_m=20.0,
    )
    # 航线在塔中心以北约 35m（≈ 0.000315°），超出 20m 缓冲半径
    offset_deg = 0.000315  # ~35m in latitude at this location
    wps = [
        RouteWaypoint(lon=117.000, lat=36.701 + offset_deg, altitude_m=40.0),
        RouteWaypoint(lon=117.002, lat=36.701 + offset_deg, altitude_m=40.0),
    ]
    rep = detect_obstacle_conflicts(wps, [tower], dem=None)
    assert not rep.has_conflict, (
        f"路线在缓冲区外应无冲突，实际: {[x.obstacle_id for x in rep.conflict_list]}"
    )


# ── R21.2: DEM 部分超出边界（静默跳过）──────────────────────────────────────────

def test_dem_partial_out_of_bounds():
    """R21.2: 航线部分超出 DEM 范围，超出部分静默跳过，在范围内的点仍正常检测。"""
    # DEM 覆盖 117.0-117.002, 36.70-36.702；地面高度 100m
    dem = DEMRaster(
        elevations_m=np.full((4, 4), 100.0, dtype=np.float64),
        bounds=(117.0, 36.70, 117.002, 36.702),
        resolution_m=5.0,
    )
    # 航线从 DEM 范围内出发，终点在 DEM 范围外；飞行高度 115m（DEM 内 shortfall=5m）
    wps = [
        RouteWaypoint(lon=117.0005, lat=36.701, altitude_m=115.0),   # DEM 范围内
        RouteWaypoint(lon=117.010, lat=36.701, altitude_m=115.0),    # DEM 范围外
    ]
    params = RuleEngineParams(safety_clearance_m=20.0, sampling_interval_m=50.0)
    # 不应抛出异常
    rep = detect_obstacle_conflicts(wps, [], dem, params)
    # DEM 范围内的采样点应触发告警
    assert rep.has_conflict, "DEM 范围内的点应触发 ALTITUDE_TOO_LOW"
    assert any(x.conflict_type == "ALTITUDE_TOO_LOW" for x in rep.conflict_list)

