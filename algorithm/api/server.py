import os
from pathlib import Path

from fastapi import FastAPI, HTTPException

from data.acceptance_assets import create_plane_dem_geotiff
from data.data_manager import ObstacleDataManager
from data.obstacle_loader import load_obstacles_from_json
from obstacle_conflict.sqlite_store import write_obstacles_to_sqlite

from .schemas import ConflictReportResponse, DetectRequest, ReloadResponse, StatusResponse
from .service import DetectionService

app = FastAPI(title="Drone Obstacle Detection API", version="1.0.0")

BASE_DIR = Path(__file__).parent.parent
DATA_DIR = BASE_DIR / "data"
DEFAULT_JSON_FILE = DATA_DIR / "obstacles.json"
DEFAULT_DB_FILE = DATA_DIR / "obstacles.sqlite3"
DEFAULT_DEM_FILE = DATA_DIR / "sample_dem.tif"


def _ensure_default_db(db_path: Path, seed_json: Path) -> None:
    if db_path.exists() or not seed_json.exists():
        return
    obstacles = load_obstacles_from_json(str(seed_json))
    write_obstacles_to_sqlite(db_path, obstacles, version="bootstrap-sample")


def _ensure_default_dem(dem_path: Path) -> None:
    if dem_path.exists():
        return
    create_plane_dem_geotiff(dem_path)


DB_PATH = Path(os.getenv("OBSTACLE_DB_PATH", str(DEFAULT_DB_FILE)))
DEM_PATH = Path(os.getenv("DEM_PATH", str(DEFAULT_DEM_FILE)))
RELOAD_INTERVAL_SEC = int(os.getenv("RELOAD_INTERVAL_SEC", "60"))

_ensure_default_db(DB_PATH, DEFAULT_JSON_FILE)
_ensure_default_dem(DEM_PATH)

data_manager = ObstacleDataManager(str(DB_PATH), dem_path=str(DEM_PATH), check_interval=RELOAD_INTERVAL_SEC)
data_manager.start_auto_reload()

detection_service = DetectionService(data_manager)


@app.get("/")
async def root():
    return {"message": "Drone Obstacle Detection API", "version": "1.0.0"}


@app.get("/health")
async def health():
    return {"status": "healthy"}


@app.post("/api/v1/detect", response_model=ConflictReportResponse)
async def detect_conflicts(request: DetectRequest):
    try:
        return detection_service.detect_conflicts(request)
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.get("/api/v1/status", response_model=StatusResponse)
async def status():
    try:
        return detection_service.status()
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/api/v1/reload", response_model=ReloadResponse)
async def reload_data():
    try:
        return detection_service.reload_data()
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))
