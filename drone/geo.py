"""Geodetic helpers for local North/East offsets and horizontal distance."""

from __future__ import annotations

import math
from dataclasses import dataclass

EARTH_RADIUS_M = 6_378_137.0  # WGS-84 equatorial radius in meters


@dataclass(frozen=True)
class Waypoint:
    """Global waypoint with altitude relative to home."""

    lat: float
    lon: float
    alt_m: float
    name: str = ""


def offset_latlon(
    lat_deg: float, lon_deg: float, north_m: float, east_m: float
) -> tuple[float, float]:
    """Return (lat, lon) in degrees offset by (north_m, east_m) from origin.

    Uses a local spherical tangent approximation accurate to < 0.05 m over
    hundred-meter legs.
    """
    d_lat = north_m / EARTH_RADIUS_M
    cos_lat = math.cos(math.radians(lat_deg))
    if abs(cos_lat) < 1e-12:
        raise ValueError("Cannot compute east offset at the geographic poles")
    d_lon = east_m / (EARTH_RADIUS_M * cos_lat)
    return (
        lat_deg + math.degrees(d_lat),
        lon_deg + math.degrees(d_lon),
    )


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Return horizontal great-circle distance in meters between two WGS-84 points."""
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)

    a = (
        math.sin(d_phi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(d_lambda / 2.0) ** 2
    )
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))
    return EARTH_RADIUS_M * c


def build_square_waypoints(
    origin_lat: float,
    origin_lon: float,
    alt_m: float,
    side_m: float = 80.0,
) -> list[Waypoint]:
    """Build a 4-corner square pattern starting from origin and returning to it.

    Corners proceed clockwise: North -> East -> South -> Origin.
    """
    offsets = [
        (side_m, 0.0, "Corner 1 (North)"),
        (side_m, side_m, "Corner 2 (North-East)"),
        (0.0, side_m, "Corner 3 (East)"),
        (0.0, 0.0, "Corner 4 (Start)"),
    ]
    waypoints: list[Waypoint] = []
    for north_m, east_m, name in offsets:
        lat, lon = offset_latlon(origin_lat, origin_lon, north_m, east_m)
        waypoints.append(Waypoint(lat=lat, lon=lon, alt_m=alt_m, name=name))
    return waypoints
