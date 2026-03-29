from typing import List, Literal, Optional, Tuple

from pydantic import BaseModel, Field


class WaypointRequest(BaseModel):
    lon: float
    lat: float
    altitude_m: float


class RuleParamsRequest(BaseModel):
    safety_clearance_m: float = 20.0
    sampling_interval_m: float = 50.0
    high_below_m: float = 5.0
    medium_below_m: float = 20.0


class DetectRequest(BaseModel):
    waypoints: List[WaypointRequest]
    params: Optional[RuleParamsRequest] = None


class ConflictItemResponse(BaseModel):
    obstacle_id: str
    obstacle_type: str
    conflict_point: Tuple[float, float, float]
    conflict_type: Literal["OBSTACLE_PENETRATION", "ALTITUDE_TOO_LOW"]
    risk_level: Literal["HIGH", "MEDIUM", "LOW"]
    description: str


class ConflictReportResponse(BaseModel):
    has_conflict: bool
    conflict_list: List[ConflictItemResponse] = Field(default_factory=list)


class ReloadResponse(BaseModel):
    reloaded: bool
    old_version: Optional[str] = None
    new_version: Optional[str] = None
    row_count: int = 0


class DEMStatusResponse(BaseModel):
    path: str
    exists: bool
    band: int


class StatusResponse(BaseModel):
    source_path: str
    backend: Optional[str] = None
    version: Optional[str] = None
    row_count: int = 0
    last_reload_at: Optional[float] = None
    reload_interval_sec: int
    dem: Optional[DEMStatusResponse] = None
