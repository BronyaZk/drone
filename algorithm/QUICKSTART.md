# Quick Start

## 1. Install

```bash
cd algorithm
python3 -m pip install -r requirements.txt
```

## 2. Generate Acceptance Assets

```bash
python3 scripts/generate_acceptance_data.py --output-dir generated --obstacle-count 1000000
```

This creates:

- `generated/acceptance_obstacles.sqlite3`
- `generated/acceptance_dem.tif`

## 3. Start the API

```bash
export OBSTACLE_DB_PATH="$(pwd)/generated/acceptance_obstacles.sqlite3"
export DEM_PATH="$(pwd)/generated/acceptance_dem.tif"
export RELOAD_INTERVAL_SEC=60

python3 -m uvicorn api.server:app --host 0.0.0.0 --port 8000
```

For KPI-6 validation on a 4 vCPU+ Linux machine:

```bash
python3 -m uvicorn api.server:app --workers 4 --host 127.0.0.1 --port 8000
```

## 4. API Endpoints

```bash
curl http://127.0.0.1:8000/health
curl http://127.0.0.1:8000/api/v1/status
```

```bash
curl -X POST http://127.0.0.1:8000/api/v1/detect \
  -H "Content-Type: application/json" \
  -d '{
    "waypoints": [
      {"lon": 117.0000, "lat": 36.7000, "altitude_m": 120.0},
      {"lon": 117.0100, "lat": 36.7050, "altitude_m": 120.0}
    ]
  }'
```

```bash
curl -X POST http://127.0.0.1:8000/api/v1/reload
```

## 5. Run Tests

```bash
python3 -m pytest tests -v
```

## 6. Verify KPIs

```bash
python3 scripts/verify_kpis.py --output-dir generated --obstacle-count 1000000 --qps-duration 60
```

The verifier prints a JSON report for KPI-1 through KPI-6 and exits non-zero if a required KPI fails.
