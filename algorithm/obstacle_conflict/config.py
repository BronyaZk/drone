from dataclasses import dataclass, field


@dataclass(frozen=True)
class RiskThresholds:
    """R21.1 风险等级余量阈值（米），可按区域调整。"""

    high_below_m: float = 5.0
    medium_below_m: float = 20.0

    def classify_clearance(self, clearance_m: float) -> str:
        """净空余量（相对障碍物顶或规定面）；越小风险越高。"""
        if clearance_m < self.high_below_m:
            return "HIGH"
        if clearance_m < self.medium_below_m:
            return "MEDIUM"
        return "LOW"


@dataclass
class RuleEngineParams:
    """规则引擎可配置参数 (R21.1 / R21.2)。"""

    risk_thresholds: RiskThresholds = field(default_factory=RiskThresholds)
    safety_clearance_m: float = 20.0
    sampling_interval_m: float = 50.0
