import json
from pathlib import Path
from typing import Iterable, List

from obstacle_conflict.models import BuildingObstacle, MountainObstacle, ObstacleUnion, TowerObstacle


def _parse_payload(data: dict) -> List[ObstacleUnion]:
    obstacles: List[ObstacleUnion] = []
    for item in data.get("obstacles", []):
        obs_type = item.get("type")
        if obs_type == "building":
            obstacles.append(
                BuildingObstacle(
                    obstacle_id=item["obstacle_id"],
                    footprint=[(p[0], p[1]) for p in item["footprint"]],
                    base_elevation_m=item["base_elevation_m"],
                    height_m=item["height_m"],
                )
            )
        elif obs_type == "tower":
            obstacles.append(
                TowerObstacle(
                    obstacle_id=item["obstacle_id"],
                    center=(item["center"][0], item["center"][1]),
                    tower_height_m=item["tower_height_m"],
                    base_elevation_m=item["base_elevation_m"],
                    buffer_radius_m=item["buffer_radius_m"],
                )
            )
        elif obs_type == "mountain":
            obstacles.append(
                MountainObstacle(
                    obstacle_id=item["obstacle_id"],
                    footprint=[(p[0], p[1]) for p in item["footprint"]],
                    z_min_m=item["z_min_m"],
                    z_max_m=item["z_max_m"],
                )
            )
    return obstacles


def load_obstacles_from_json(file_path: str) -> List[ObstacleUnion]:
    path = Path(file_path)
    if not path.exists():
        return []

    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    return _parse_payload(data)


def obstacle_to_payload(obstacle: ObstacleUnion) -> dict:
    if isinstance(obstacle, BuildingObstacle):
        return {
            "type": "building",
            "obstacle_id": obstacle.obstacle_id,
            "footprint": [[lon, lat] for lon, lat in obstacle.footprint],
            "base_elevation_m": obstacle.base_elevation_m,
            "height_m": obstacle.height_m,
        }
    if isinstance(obstacle, TowerObstacle):
        return {
            "type": "tower",
            "obstacle_id": obstacle.obstacle_id,
            "center": [obstacle.center[0], obstacle.center[1]],
            "tower_height_m": obstacle.tower_height_m,
            "base_elevation_m": obstacle.base_elevation_m,
            "buffer_radius_m": obstacle.buffer_radius_m,
        }
    if isinstance(obstacle, MountainObstacle):
        return {
            "type": "mountain",
            "obstacle_id": obstacle.obstacle_id,
            "footprint": [[lon, lat] for lon, lat in obstacle.footprint],
            "z_min_m": obstacle.z_min_m,
            "z_max_m": obstacle.z_max_m,
        }
    raise TypeError(type(obstacle))


def dump_obstacles_to_json(file_path: str, obstacles: Iterable[ObstacleUnion]) -> None:
    path = Path(file_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"obstacles": [obstacle_to_payload(ob) for ob in obstacles]}, f, ensure_ascii=False, indent=2)
