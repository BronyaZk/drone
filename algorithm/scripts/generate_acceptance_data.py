from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from data.acceptance_assets import create_plane_dem_geotiff, generate_obstacles
from obstacle_conflict.sqlite_store import write_obstacles_to_sqlite


def build_assets(output_dir: Path, obstacle_count: int, force: bool) -> dict[str, object]:
    output_dir.mkdir(parents=True, exist_ok=True)
    db_path = output_dir / "acceptance_obstacles.sqlite3"
    dem_path = output_dir / "acceptance_dem.tif"

    if force or not db_path.exists():
        db_meta = write_obstacles_to_sqlite(
            db_path,
            generate_obstacles(obstacle_count),
            version=f"acceptance-{obstacle_count}",
        )
    else:
        db_meta = {"path": str(db_path), "reused": True}

    if force or not dem_path.exists():
        dem_meta = create_plane_dem_geotiff(dem_path)
    else:
        dem_meta = {"path": str(dem_path), "reused": True}

    return {
        "output_dir": str(output_dir),
        "obstacles": db_meta,
        "dem": dem_meta,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate SQLite obstacle DB and GeoTIFF DEM for KPI acceptance.")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "generated")
    parser.add_argument("--obstacle-count", type=int, default=1_000_000)
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()

    meta = build_assets(args.output_dir, args.obstacle_count, args.force)
    print(json.dumps(meta, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
