import json
import os
import tempfile
import time
from pathlib import Path

import pytest

from data.data_manager import ObstacleDataManager


def test_initial_load():
    data_file = Path(__file__).parent.parent / "data" / "obstacles.json"
    manager = ObstacleDataManager(str(data_file))
    detector = manager.get_detector()
    assert detector is not None


def test_hot_reload():
    with tempfile.NamedTemporaryFile(mode="w", suffix=".json", delete=False) as f:
        initial_data = {
            "obstacles": [
                {
                    "type": "building",
                    "obstacle_id": "B_TEST",
                    "footprint": [[117.0, 36.7], [117.001, 36.7], [117.001, 36.701], [117.0, 36.701]],
                    "base_elevation_m": 0.0,
                    "height_m": 50.0,
                }
            ]
        }
        json.dump(initial_data, f)
        temp_file = f.name

    try:
        manager = ObstacleDataManager(temp_file, check_interval=1)
        manager.start_auto_reload()

        time.sleep(0.5)

        updated_data = {
            "obstacles": [
                {
                    "type": "building",
                    "obstacle_id": "B_TEST",
                    "footprint": [[117.0, 36.7], [117.001, 36.7], [117.001, 36.701], [117.0, 36.701]],
                    "base_elevation_m": 0.0,
                    "height_m": 50.0,
                },
                {
                    "type": "tower",
                    "obstacle_id": "T_NEW",
                    "center": [117.005, 36.700],
                    "tower_height_m": 80.0,
                    "base_elevation_m": 0.0,
                    "buffer_radius_m": 30.0,
                },
            ]
        }
        with open(temp_file, "w") as f:
            json.dump(updated_data, f)

        time.sleep(2)

        detector = manager.get_detector()
        assert detector is not None

        manager.stop_auto_reload()
    finally:
        os.unlink(temp_file)


def test_manual_reload():
    with tempfile.NamedTemporaryFile(mode="w", suffix=".json", delete=False) as f:
        initial_data = {"obstacles": []}
        json.dump(initial_data, f)
        temp_file = f.name

    try:
        manager = ObstacleDataManager(temp_file)

        updated_data = {
            "obstacles": [
                {
                    "type": "building",
                    "obstacle_id": "B_MANUAL",
                    "footprint": [[117.0, 36.7], [117.001, 36.7], [117.001, 36.701], [117.0, 36.701]],
                    "base_elevation_m": 0.0,
                    "height_m": 50.0,
                }
            ]
        }
        with open(temp_file, "w") as f:
            json.dump(updated_data, f)

        time.sleep(0.1)
        manager.reload_now()

        detector = manager.get_detector()
        assert detector is not None
    finally:
        os.unlink(temp_file)
