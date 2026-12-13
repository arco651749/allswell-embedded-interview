"""End-to-end integration tests for Parts 1, 2, 3, and Bonus over real MAVLink TCP."""

from __future__ import annotations

import pytest

import bonus_auto_mission
import part1_takeoff
import part2_square
import part3_failsafe
from drone.geo import build_square_waypoints, haversine_m
from tests.mock_sitl import HOME_LAT, HOME_LON, MockArduCopterSITL


def test_part1_takeoff_success(capsys) -> None:
    with MockArduCopterSITL(ekf_ready_delay_s=0.25) as sitl:
        rc = part1_takeoff.main(["--connect", sitl.connection_string])
        assert rc == 0
        out = capsys.readouterr().out
        assert "REACHED" in out
        assert sitl.armed is True
        assert abs(sitl.alt_rel_m - 15.0) <= 0.5


def test_part1_arm_rejected_exits_nonzero_without_traceback(capsys) -> None:
    with MockArduCopterSITL(ekf_ready_delay_s=0.1, reject_arm=True) as sitl:
        rc = part1_takeoff.main(["--connect", sitl.connection_string])
        assert rc == 1
        captured = capsys.readouterr()
        assert "ERROR:" in captured.err
        assert "MAV_RESULT_FAILED" in captured.err
        assert "PreArm: Need Position Estimate" in captured.err
        assert "Traceback" not in captured.err


def test_part2_square_and_rtl(capsys) -> None:
    with MockArduCopterSITL(ekf_ready_delay_s=0.1, horiz_speed_mps=60.0) as sitl:
        rc = part2_square.main(["--connect", sitl.connection_string])
        assert rc == 0
        out = capsys.readouterr().out
        assert "Landed and disarmed" in out
        assert sitl.armed is False
        assert sitl.alt_rel_m <= 0.5

        # Verify all 4 corners of the 80 m square were reached within 2 m.
        expected = build_square_waypoints(HOME_LAT, HOME_LON, alt_m=15.0, side_m=80.0)
        for wp in expected:
            min_dist = min(
                haversine_m(lat, lon, wp.lat, wp.lon) for lat, lon in sitl.visited_positions
            )
            assert min_dist <= 2.0, f"Never reached {wp.name} (closest={min_dist:.2f}m)"


def test_part3_battery_failsafe_aborts_and_stops_gotos(capsys) -> None:
    with MockArduCopterSITL(
        ekf_ready_delay_s=0.1,
        horiz_speed_mps=20.0,  # ~4s per 80m leg so 1.2s delay triggers mid-square
        sim_batt_voltage=12.6,
    ) as sitl:
        rc = part3_failsafe.main(
            ["--connect", sitl.connection_string, "--inject-delay", "1.2"]
        )
        assert rc == 0
        out = capsys.readouterr().out
        assert "Confirmed SIM_BATT_VOLTAGE=10.50 V" in out
        assert "ABORT TRIGGERED" in out
        assert "Vehicle landed and disarmed" in out

        # Vehicle must be safely landed and disarmed.
        assert sitl.armed is False
        assert sitl.alt_rel_m <= 0.5
        assert sitl.rtl_commanded_mono is not None

        # Safety invariant: zero SET_POSITION_TARGET_GLOBAL_INT packets sent after RTL.
        gotos_after_rtl = [
            g for g in sitl.recorded_gotos if g.mono_ts > sitl.rtl_commanded_mono
        ]
        assert gotos_after_rtl == [], f"Found goto commands after RTL: {gotos_after_rtl}"

        # Parameter restored cleanly after landing (MAVLink REAL32 precision).
        assert sitl.params["SIM_BATT_VOLTAGE"] == pytest.approx(12.6, abs=1e-4)


def test_bonus_auto_mission_upload_and_execute(capsys) -> None:
    with MockArduCopterSITL(ekf_ready_delay_s=0.1, horiz_speed_mps=60.0) as sitl:
        rc = bonus_auto_mission.main(["--connect", sitl.connection_string])
        assert rc == 0
        out = capsys.readouterr().out
        assert "Mission upload confirmed" in out
        assert "AUTO mission completed: landed and disarmed." in out
        assert len(sitl.mission_items) == 7  # home + takeoff + 4 corners + RTL
        assert sitl.armed is False
        assert sitl.alt_rel_m <= 0.5
