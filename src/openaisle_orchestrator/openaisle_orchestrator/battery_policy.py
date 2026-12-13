"""Battery thresholds and energy estimates for task admission.

Defaults (20 % low, 80 % recharge target) are simulation settings from the
specification, not validated limits. Energy estimates use the hardware
profile's simplified power model; with ``battery_source`` other than a real
battery-management system the dashboard labels levels as estimates.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class BatteryPolicy:
    enabled: bool
    low_pct: float
    recharge_pct: float
    capacity_wh: float
    idle_w: float
    drive_w_per_mps: float
    arm_active_w: float
    nominal_speed_mps: float = 0.5
    seconds_per_pick: float = 30.0
    safety_margin_pct: float = 5.0

    @classmethod
    def from_config(cls, config_data: dict, hardware: dict) -> "BatteryPolicy":
        battery = config_data["fleet"]["battery"]
        model = hardware["battery"]
        return cls(enabled=battery["enabled"], low_pct=battery["low_threshold_pct"],
                   recharge_pct=battery["recharge_target_pct"], capacity_wh=model["capacity_wh"],
                   idle_w=model["idle_w"], drive_w_per_mps=model["drive_w_per_mps"],
                   arm_active_w=model["arm_active_w"])

    def accepts_work(self, pct: float | None) -> bool:
        if not self.enabled:
            return True
        return pct is not None and pct > self.low_pct

    def needs_charge(self, pct: float | None) -> bool:
        return self.enabled and pct is not None and pct <= self.low_pct

    def charged(self, pct: float | None) -> bool:
        return not self.enabled or (pct is not None and pct >= self.recharge_pct)

    def estimate_pct(self, distance_m: float, manipulations: int = 0) -> float:
        drive_s = distance_m / self.nominal_speed_mps
        arm_s = manipulations * self.seconds_per_pick
        wh = (self.idle_w * (drive_s + arm_s) + self.drive_w_per_mps * self.nominal_speed_mps * drive_s
              + self.arm_active_w * arm_s) / 3600.0
        return 100.0 * wh / self.capacity_wh

    def can_complete(self, pct: float | None, distance_m: float, manipulations: int, return_to_dock_m: float) -> bool:
        """Whether the task plus the trip to a dock fits above the safety margin."""
        if not self.enabled:
            return True
        if pct is None:
            return False
        needed = self.estimate_pct(distance_m + return_to_dock_m, manipulations)
        return pct - needed >= self.safety_margin_pct
