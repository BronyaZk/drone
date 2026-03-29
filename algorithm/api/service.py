from typing import Optional

from obstacle_conflict.config import RiskThresholds, RuleEngineParams
from obstacle_conflict.models import RouteWaypoint

from .schemas import ConflictReportResponse, DetectRequest, ReloadResponse, StatusResponse


class DetectionService:
    def __init__(self, data_manager):
        self.data_manager = data_manager

    def _build_params(self, request: DetectRequest) -> RuleEngineParams:
        params = RuleEngineParams()
        if request.params:
            thresholds = RiskThresholds(
                high_below_m=request.params.high_below_m, medium_below_m=request.params.medium_below_m
            )
            params = RuleEngineParams(
                risk_thresholds=thresholds,
                safety_clearance_m=request.params.safety_clearance_m,
                sampling_interval_m=request.params.sampling_interval_m,
            )
        return params

    def detect_conflicts(self, request: DetectRequest) -> ConflictReportResponse:
        waypoints = [RouteWaypoint(lon=wp.lon, lat=wp.lat, altitude_m=wp.altitude_m) for wp in request.waypoints]
        params = self._build_params(request)

        detector = self.data_manager.get_detector()
        report = detector.detect(waypoints, dem=self.data_manager.get_dem(), params=params)

        return ConflictReportResponse(
            has_conflict=report.has_conflict,
            conflict_list=[
                {
                    "obstacle_id": item.obstacle_id,
                    "obstacle_type": item.obstacle_type,
                    "conflict_point": item.conflict_point,
                    "conflict_type": item.conflict_type,
                    "risk_level": item.risk_level,
                    "description": item.description,
                }
                for item in report.conflict_list
            ],
        )

    def reload_data(self) -> ReloadResponse:
        return ReloadResponse(**self.data_manager.reload_now(force=True))

    def status(self) -> StatusResponse:
        return StatusResponse(**self.data_manager.status())
