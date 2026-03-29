# R21 KPI Verification Guide

This repository now verifies the #21 obstacle-conflict acceptance KPIs through generated SQLite/GeoTIFF assets plus deterministic scripts.

## Assets

Generate the acceptance dataset first:

```bash
cd algorithm
python3 scripts/generate_acceptance_data.py --output-dir generated --obstacle-count 1000000
```

Output:

- `generated/acceptance_obstacles.sqlite3`
- `generated/acceptance_dem.tif`

## Single Command Verification

```bash
python3 scripts/verify_kpis.py --output-dir generated --obstacle-count 1000000 --qps-duration 60
```

The script checks:

- `KPI-1`: 50-waypoint route detector P95 latency `<= 300ms`
- `KPI-2`: SQLite obstacle database row count `>= 1,000,000` and query plan uses `obstacle_rtree`
- `KPI-3`: seeded differential validation between in-memory detector and SQLite-backed detector with zero false negatives
- `KPI-4`: analytical plane GeoTIFF DEM query max absolute error `<= 1m`
- `KPI-5`: obstacle database version update becomes visible through `ObstacleDataManager` within the allowed window
- `KPI-6`: HTTP throughput `>= 80 QPS` on Linux 4 vCPU+ baseline with 4 uvicorn workers

## API Runtime

```bash
export OBSTACLE_DB_PATH="$(pwd)/generated/acceptance_obstacles.sqlite3"
export DEM_PATH="$(pwd)/generated/acceptance_dem.tif"
export RELOAD_INTERVAL_SEC=60

python3 -m uvicorn api.server:app --workers 4 --host 127.0.0.1 --port 8000
```

Service endpoints:

- `GET /health`
- `GET /api/v1/status`
- `POST /api/v1/detect`
- `POST /api/v1/reload`

## Notes

- The default app bootstraps a small sample SQLite DB and sample GeoTIFF DEM under `data/` if explicit paths are not provided.
- Large acceptance assets are generated at runtime and ignored by git.
- KPI-6 is only asserted on machines with at least 4 logical CPUs; lower-spec machines report the measurement as skipped.
