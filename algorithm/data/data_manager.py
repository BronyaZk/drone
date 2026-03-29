import logging
import os
import threading
import time
from pathlib import Path
from typing import Any, Optional

from obstacle_conflict.detector import ObstacleConflictDetector
from obstacle_conflict.models import GeoTIFFDEM

from .obstacle_loader import load_obstacles_from_json
from obstacle_conflict.sqlite_store import read_metadata

logger = logging.getLogger(__name__)


class ObstacleDataManager:
    def __init__(
        self,
        data_file: str,
        dem_path: Optional[str] = None,
        ref_lon: float = 117.0,
        ref_lat: float = 36.7,
        check_interval: int = 60,
    ):
        self.data_file = Path(data_file)
        self.dem_path = Path(dem_path) if dem_path else None
        self.ref_lon = ref_lon
        self.ref_lat = ref_lat
        self.check_interval = check_interval
        self._detector: Optional[ObstacleConflictDetector] = None
        self._dem = GeoTIFFDEM(self.dem_path) if self.dem_path else None
        self._lock = threading.RLock()
        self._last_mtime: Optional[float] = None
        self._source_version: Optional[str] = None
        self._row_count: int = 0
        self._last_reload_at: Optional[float] = None
        self._reload_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._load_initial_data()

    def _is_sqlite_source(self) -> bool:
        return self.data_file.suffix.lower() in {".sqlite", ".sqlite3", ".db"}

    def _load_initial_data(self):
        with self._lock:
            self._detector, self._source_version, self._row_count = self._build_detector()
            self._last_reload_at = time.time()
            if self.data_file.exists() and not self._is_sqlite_source():
                self._last_mtime = os.path.getmtime(self.data_file)
        logger.info("Loaded %s obstacles from %s", self._row_count, self.data_file)

    def _build_detector(self) -> tuple[ObstacleConflictDetector, Optional[str], int]:
        if self._is_sqlite_source():
            detector = ObstacleConflictDetector.from_sqlite(str(self.data_file))
            meta = detector.metadata()
            return detector, meta.get("version"), int(meta.get("row_count", 0))

        obstacles = load_obstacles_from_json(str(self.data_file))
        detector = ObstacleConflictDetector(obstacles, self.ref_lon, self.ref_lat)
        version = None
        if self.data_file.exists():
            version = str(os.path.getmtime(self.data_file))
        return detector, version, len(obstacles)

    def start_auto_reload(self):
        if self._reload_thread is None or not self._reload_thread.is_alive():
            self._stop_event.clear()
            self._reload_thread = threading.Thread(target=self._reload_loop, daemon=True)
            self._reload_thread.start()
            logger.info(f"Started auto-reload thread (check interval: {self.check_interval}s)")

    def stop_auto_reload(self):
        if self._reload_thread and self._reload_thread.is_alive():
            self._stop_event.set()
            self._reload_thread.join(timeout=5)
            logger.info("Stopped auto-reload thread")

    def _reload_loop(self):
        while not self._stop_event.is_set():
            time.sleep(self.check_interval)
            if self._check_for_updates():
                self._rebuild_detector()

    def _check_for_updates(self) -> bool:
        if not self.data_file.exists():
            return False
        if self._is_sqlite_source():
            current_version = read_metadata(self.data_file).get("version")
            return current_version != self._source_version
        current_mtime = os.path.getmtime(self.data_file)
        if self._last_mtime is None or current_mtime > self._last_mtime:
            return True
        return False

    def _rebuild_detector(self) -> bool:
        try:
            new_detector, version, row_count = self._build_detector()
            with self._lock:
                self._detector = new_detector
                self._source_version = version
                self._row_count = row_count
                self._last_reload_at = time.time()
                if self.data_file.exists() and not self._is_sqlite_source():
                    self._last_mtime = os.path.getmtime(self.data_file)
            logger.info("Reloaded %s obstacles from %s", row_count, self.data_file)
            return True
        except Exception as e:
            logger.error(f"Failed to reload obstacles: {e}")
            return False

    def get_detector(self) -> ObstacleConflictDetector:
        with self._lock:
            if self._detector is None:
                raise RuntimeError("Detector not initialized")
            return self._detector

    def get_dem(self):
        return self._dem

    def reload_now(self, force: bool = True) -> dict[str, Any]:
        old_version = self._source_version
        reloaded = False
        if force or self._check_for_updates():
            reloaded = self._rebuild_detector()
        return {
            "reloaded": reloaded,
            "old_version": old_version,
            "new_version": self._source_version,
            "row_count": self._row_count,
        }

    def status(self) -> dict[str, Any]:
        detector_meta = self.get_detector().metadata()
        return {
            "source_path": str(self.data_file),
            "backend": detector_meta.get("backend"),
            "version": detector_meta.get("version"),
            "row_count": detector_meta.get("row_count", self._row_count),
            "last_reload_at": self._last_reload_at,
            "reload_interval_sec": self.check_interval,
            "dem": self._dem.status() if self._dem else None,
        }
