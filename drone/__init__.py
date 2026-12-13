"""Shared MAVLink drone controller package for Allswell embedded interview."""

from .controller import (
    Drone,
    DroneError,
    MissionAbortedError,
    MissionItemSpec,
    TelemetrySnapshot,
)
from .failsafe import BatteryFailsafeMonitor
from .geo import Waypoint, build_square_waypoints, haversine_m, offset_latlon

__all__ = [
    "BatteryFailsafeMonitor",
    "Drone",
    "DroneError",
    "MissionAbortedError",
    "MissionItemSpec",
    "TelemetrySnapshot",
    "Waypoint",
    "build_square_waypoints",
    "haversine_m",
    "offset_latlon",
]
