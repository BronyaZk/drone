from __future__ import annotations

import json
import os
import sqlite3
import threading
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable

from obstacle_conflict.models import BuildingObstacle, MountainObstacle, ObstacleUnion, TowerObstacle
from obstacle_conflict.spatial_index import obstacle_bounds_deg

SCHEMA_SQL = """
PRAGMA synchronous=NORMAL;
CREATE TABLE IF NOT EXISTS obstacles (
    id INTEGER PRIMARY KEY,
    obstacle_id TEXT NOT NULL,
    obstacle_type TEXT NOT NULL,
    geometry_json TEXT NOT NULL,
    base_elevation_m REAL,
    height_m REAL,
    tower_height_m REAL,
    buffer_radius_m REAL,
    z_min_m REAL,
    z_max_m REAL
);
CREATE VIRTUAL TABLE IF NOT EXISTS obstacle_rtree USING rtree(
    id,
    min_lon, max_lon,
    min_lat, max_lat
);
CREATE TABLE IF NOT EXISTS metadata (
    id INTEGER PRIMARY KEY CHECK (id = 1),
    version TEXT NOT NULL,
    row_count INTEGER NOT NULL,
    updated_at TEXT NOT NULL
);
"""

SELECT_BOUNDS_SQL = """
SELECT
    o.id,
    o.obstacle_id,
    o.obstacle_type,
    o.geometry_json,
    o.base_elevation_m,
    o.height_m,
    o.tower_height_m,
    o.buffer_radius_m,
    o.z_min_m,
    o.z_max_m
FROM obstacle_rtree r
JOIN obstacles o ON o.id = r.id
WHERE r.min_lon <= ?
  AND r.max_lon >= ?
  AND r.min_lat <= ?
  AND r.max_lat >= ?
"""


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sqlite_connect(db_path: Path, readonly: bool = False) -> sqlite3.Connection:
    if readonly:
        uri = f"file:{db_path}?mode=ro"
        conn = sqlite3.connect(uri, uri=True, check_same_thread=False)
    else:
        conn = sqlite3.connect(str(db_path), check_same_thread=False)
    conn.row_factory = sqlite3.Row
    return conn


def serialize_obstacle(obstacle: ObstacleUnion) -> tuple[str, str, dict[str, object]]:
    if isinstance(obstacle, BuildingObstacle):
        return obstacle.obstacle_id, "building", {
            "footprint": obstacle.footprint,
            "base_elevation_m": obstacle.base_elevation_m,
            "height_m": obstacle.height_m,
        }
    if isinstance(obstacle, TowerObstacle):
        return obstacle.obstacle_id, "tower", {
            "center": obstacle.center,
            "tower_height_m": obstacle.tower_height_m,
            "base_elevation_m": obstacle.base_elevation_m,
            "buffer_radius_m": obstacle.buffer_radius_m,
        }
    if isinstance(obstacle, MountainObstacle):
        return obstacle.obstacle_id, "mountain", {
            "footprint": obstacle.footprint,
            "z_min_m": obstacle.z_min_m,
            "z_max_m": obstacle.z_max_m,
        }
    raise TypeError(type(obstacle))


def deserialize_obstacle(row: sqlite3.Row) -> ObstacleUnion:
    payload = json.loads(row["geometry_json"])
    obstacle_type = row["obstacle_type"]
    if obstacle_type == "building":
        return BuildingObstacle(
            obstacle_id=row["obstacle_id"],
            footprint=[(float(p[0]), float(p[1])) for p in payload["footprint"]],
            base_elevation_m=float(row["base_elevation_m"]),
            height_m=float(row["height_m"]),
        )
    if obstacle_type == "tower":
        return TowerObstacle(
            obstacle_id=row["obstacle_id"],
            center=(float(payload["center"][0]), float(payload["center"][1])),
            tower_height_m=float(row["tower_height_m"]),
            base_elevation_m=float(row["base_elevation_m"]),
            buffer_radius_m=float(row["buffer_radius_m"]),
        )
    if obstacle_type == "mountain":
        return MountainObstacle(
            obstacle_id=row["obstacle_id"],
            footprint=[(float(p[0]), float(p[1])) for p in payload["footprint"]],
            z_min_m=float(row["z_min_m"]),
            z_max_m=float(row["z_max_m"]),
        )
    raise ValueError(f"unsupported obstacle_type: {obstacle_type}")


def read_metadata(db_path: str | Path) -> dict[str, object]:
    path = Path(db_path)
    if not path.exists():
        return {"version": None, "row_count": 0, "updated_at": None}
    conn = _sqlite_connect(path, readonly=True)
    try:
        row = conn.execute("SELECT version, row_count, updated_at FROM metadata WHERE id = 1").fetchone()
        if row is None:
            return {"version": None, "row_count": 0, "updated_at": None}
        return {
            "version": row["version"],
            "row_count": int(row["row_count"]),
            "updated_at": row["updated_at"],
        }
    finally:
        conn.close()


def write_obstacles_to_sqlite(
    db_path: str | Path,
    obstacles: Iterable[ObstacleUnion],
    *,
    version: str | None = None,
) -> dict[str, object]:
    target = Path(db_path)
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = target.with_suffix(target.suffix + ".tmp")
    if tmp_path.exists():
        tmp_path.unlink()

    conn = _sqlite_connect(tmp_path, readonly=False)
    version = version or _now_iso()
    updated_at = _now_iso()
    row_count = 0
    try:
        conn.executescript(SCHEMA_SQL)
        obstacle_rows: list[tuple[object, ...]] = []
        rtree_rows: list[tuple[object, ...]] = []
        for idx, obstacle in enumerate(obstacles, start=1):
            obstacle_id, obstacle_type, payload = serialize_obstacle(obstacle)
            bounds = obstacle_bounds_deg(obstacle)
            obstacle_rows.append(
                (
                    idx,
                    obstacle_id,
                    obstacle_type,
                    json.dumps(payload, ensure_ascii=True),
                    getattr(obstacle, "base_elevation_m", None),
                    getattr(obstacle, "height_m", None),
                    getattr(obstacle, "tower_height_m", None),
                    getattr(obstacle, "buffer_radius_m", None),
                    getattr(obstacle, "z_min_m", None),
                    getattr(obstacle, "z_max_m", None),
                )
            )
            rtree_rows.append((idx, bounds[0], bounds[2], bounds[1], bounds[3]))
            row_count = idx
            if len(obstacle_rows) >= 5000:
                conn.executemany(
                    """
                    INSERT INTO obstacles (
                        id, obstacle_id, obstacle_type, geometry_json,
                        base_elevation_m, height_m, tower_height_m, buffer_radius_m,
                        z_min_m, z_max_m
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    obstacle_rows,
                )
                conn.executemany(
                    "INSERT INTO obstacle_rtree (id, min_lon, max_lon, min_lat, max_lat) VALUES (?, ?, ?, ?, ?)",
                    rtree_rows,
                )
                obstacle_rows.clear()
                rtree_rows.clear()

        if obstacle_rows:
            conn.executemany(
                """
                INSERT INTO obstacles (
                    id, obstacle_id, obstacle_type, geometry_json,
                    base_elevation_m, height_m, tower_height_m, buffer_radius_m,
                    z_min_m, z_max_m
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                obstacle_rows,
            )
            conn.executemany(
                "INSERT INTO obstacle_rtree (id, min_lon, max_lon, min_lat, max_lat) VALUES (?, ?, ?, ?, ?)",
                rtree_rows,
            )

        conn.execute(
            "INSERT INTO metadata (id, version, row_count, updated_at) VALUES (1, ?, ?, ?)",
            (version, row_count, updated_at),
        )
        conn.commit()
    finally:
        conn.close()

    os.replace(tmp_path, target)
    return {
        "version": version,
        "row_count": row_count,
        "updated_at": updated_at,
        "path": str(target),
    }


class SqliteObstacleStore:
    def __init__(self, db_path: str | Path):
        self.db_path = Path(db_path)
        self._local = threading.local()

    def _conn(self) -> sqlite3.Connection:
        conn = getattr(self._local, "conn", None)
        if conn is None:
            conn = _sqlite_connect(self.db_path, readonly=True)
            self._local.conn = conn
        return conn

    def query_bounds(self, bounds: tuple[float, float, float, float]) -> list[ObstacleUnion]:
        west, south, east, north = bounds
        rows = self._conn().execute(SELECT_BOUNDS_SQL, (east, west, north, south)).fetchall()
        return [deserialize_obstacle(row) for row in rows]

    def count(self) -> int:
        meta = self.metadata()
        return int(meta["row_count"])

    def metadata(self) -> dict[str, object]:
        meta = read_metadata(self.db_path)
        meta["backend"] = "sqlite-rtree"
        meta["path"] = str(self.db_path)
        return meta

    def explain_query_plan(self, bounds: tuple[float, float, float, float]) -> list[str]:
        west, south, east, north = bounds
        rows = self._conn().execute(
            f"EXPLAIN QUERY PLAN {SELECT_BOUNDS_SQL}",
            (east, west, north, south),
        ).fetchall()
        return [" | ".join(str(value) for value in row) for row in rows]
