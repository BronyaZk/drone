import pytest
from fastapi.testclient import TestClient

from api.server import app

client = TestClient(app)


def test_root():
    response = client.get("/")
    assert response.status_code == 200
    assert "message" in response.json()


def test_health():
    response = client.get("/health")
    assert response.status_code == 200
    assert response.json()["status"] == "healthy"


def test_status():
    response = client.get("/api/v1/status")
    assert response.status_code == 200
    data = response.json()
    assert data["backend"] in {"sqlite-rtree", "memory-rtree", "empty"}
    assert "row_count" in data
    if data["dem"] is not None:
        assert "path" in data["dem"]


def test_detect_no_conflict():
    request_data = {
        "waypoints": [
            {"lon": 117.05, "lat": 36.75, "altitude_m": 500.0},
            {"lon": 117.06, "lat": 36.76, "altitude_m": 500.0},
        ]
    }
    response = client.post("/api/v1/detect", json=request_data)
    assert response.status_code == 200
    data = response.json()
    assert "has_conflict" in data
    assert "conflict_list" in data


def test_detect_with_conflict():
    request_data = {
        "waypoints": [
            {"lon": 116.999, "lat": 36.7005, "altitude_m": 100.0},
            {"lon": 117.002, "lat": 36.7005, "altitude_m": 30.0},
        ]
    }
    response = client.post("/api/v1/detect", json=request_data)
    assert response.status_code == 200
    data = response.json()
    assert "has_conflict" in data
    assert "conflict_list" in data


def test_detect_with_params():
    request_data = {
        "waypoints": [
            {"lon": 117.05, "lat": 36.75, "altitude_m": 200.0},
            {"lon": 117.06, "lat": 36.76, "altitude_m": 200.0},
        ],
        "params": {"safety_clearance_m": 30.0, "sampling_interval_m": 100.0},
    }
    response = client.post("/api/v1/detect", json=request_data)
    assert response.status_code == 200
    data = response.json()
    assert "has_conflict" in data


def test_reload_endpoint():
    response = client.post("/api/v1/reload")
    assert response.status_code == 200
    data = response.json()
    assert "reloaded" in data
    assert "row_count" in data
