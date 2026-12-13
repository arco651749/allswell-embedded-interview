"""Unit tests for geodetic helpers and square waypoint generation."""

from __future__ import annotations

import math

import pytest

from drone.geo import build_square_waypoints, haversine_m, offset_latlon

CANBERRA_LAT = -35.363261
CANBERRA_LON = 149.165230


def test_offset_and_haversine_roundtrip() -> None:
    lat2, lon2 = offset_latlon(CANBERRA_LAT, CANBERRA_LON, north_m=80.0, east_m=0.0)
    assert lat2 > CANBERRA_LAT
    assert lon2 == pytest.approx(CANBERRA_LON, abs=1e-9)
    assert haversine_m(CANBERRA_LAT, CANBERRA_LON, lat2, lon2) == pytest.approx(80.0, abs=0.05)


def test_square_waypoints_geometry() -> None:
    wps = build_square_waypoints(CANBERRA_LAT, CANBERRA_LON, alt_m=15.0, side_m=80.0)
    assert len(wps) == 4

    # All legs must be 80 m and final corner returns to exact origin.
    prev_lat, prev_lon = CANBERRA_LAT, CANBERRA_LON
    for wp in wps:
        assert wp.alt_m == 15.0
        leg_m = haversine_m(prev_lat, prev_lon, wp.lat, wp.lon)
        assert leg_m == pytest.approx(80.0, abs=0.05)
        prev_lat, prev_lon = wp.lat, wp.lon

    # Diagonal from start to Corner 2 must be 80 * sqrt(2) meters.
    diag_m = haversine_m(CANBERRA_LAT, CANBERRA_LON, wps[1].lat, wps[1].lon)
    assert diag_m == pytest.approx(80.0 * math.sqrt(2.0), abs=0.1)

    # Final corner returns to start.
    assert haversine_m(CANBERRA_LAT, CANBERRA_LON, wps[-1].lat, wps[-1].lon) == pytest.approx(
        0.0, abs=1e-6
    )
