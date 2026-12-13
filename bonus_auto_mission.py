"""Bonus — Upload the 80 m square as a proper MAVLink AUTO mission and fly it.

Uses the MAVLink Mission Protocol handshake:
  MISSION_CLEAR_ALL -> MISSION_ACK
  MISSION_COUNT -> (MISSION_REQUEST_INT / MISSION_REQUEST -> MISSION_ITEM_INT)* -> MISSION_ACK

Item layout follows ArduCopter conventions:
  seq 0: Home placeholder (ArduPilot always stores home at index 0)
  seq 1: MAV_CMD_NAV_TAKEOFF to 15 m
  seq 2..5: Four 80 m square MAV_CMD_NAV_WAYPOINT items (2 m acceptance radius)
  seq 6: MAV_CMD_NAV_RETURN_TO_LAUNCH
"""

from __future__ import annotations

import argparse
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

from pymavlink import mavutil

from drone import Drone, DroneError, MissionItemSpec, build_square_waypoints
from part1_takeoff import DEFAULT_CONNECTION, TARGET_ALT_M
from part2_square import CORNER_TOLERANCE_M, SQUARE_SIDE_M


def build_auto_square_mission(
    home_lat: float,
    home_lon: float,
    alt_m: float = TARGET_ALT_M,
    side_m: float = SQUARE_SIDE_M,
    acceptance_radius_m: float = CORNER_TOLERANCE_M,
) -> list[MissionItemSpec]:
    """Construct the ArduCopter AUTO mission item list for the 80 m square + RTL."""
    rel_frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    corners = build_square_waypoints(home_lat, home_lon, alt_m=alt_m, side_m=side_m)

    items: list[MissionItemSpec] = [
        # seq 0: Home placeholder required by ArduPilot Mission Protocol.
        MissionItemSpec(
            command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            lat=home_lat,
            lon=home_lon,
            alt_m=0.0,
        ),
        # seq 1: Takeoff to target altitude.
        MissionItemSpec(
            command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            frame=rel_frame,
            lat=home_lat,
            lon=home_lon,
            alt_m=alt_m,
        ),
    ]

    # seq 2..5: Square corners.
    for wp in corners:
        items.append(
            MissionItemSpec(
                command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                frame=rel_frame,
                lat=wp.lat,
                lon=wp.lon,
                alt_m=wp.alt_m,
                param2=acceptance_radius_m,
            )
        )

    # seq 6: Return to launch and land.
    items.append(
        MissionItemSpec(
            command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            frame=rel_frame,
        )
    )
    return items


def run_auto_mission(
    drone: Drone,
    alt_m: float = TARGET_ALT_M,
    side_m: float = SQUARE_SIDE_M,
) -> None:
    """Wait for readiness, upload AUTO square mission, arm, execute, and wait for disarm."""
    print("Waiting for EKF/GPS position estimate to converge ...")
    snap = drone.wait_until_ready(timeout=90.0)
    assert snap.lat is not None and snap.lon is not None
    print(f"Vehicle ready at ({snap.lat:.6f}, {snap.lon:.6f}).")

    items = build_auto_square_mission(snap.lat, snap.lon, alt_m=alt_m, side_m=side_m)
    print(f"Uploading {len(items)} mission items via MAVLink Mission Protocol ...")
    drone.upload_mission(items, timeout=15.0)
    print("Mission upload confirmed (MAV_MISSION_ACCEPTED).")

    # Arm in GUIDED first (ArduCopter requires a guided/stabilized armable mode
    # before switching into AUTO and starting the mission).
    print("Switching to GUIDED mode and arming ...")
    drone.set_mode("GUIDED", timeout=10.0)
    drone.arm(timeout=30.0)

    print("Switching to AUTO mode and starting mission ...")
    drone.start_auto_mission(timeout=10.0)
    print("AUTO mission running. Monitoring progress until landing and disarm ...")

    drone.wait_landed_and_disarmed(
        timeout=300.0,
        on_progress=lambda s: print(
            f"  [AUTO] mode={s.mode} armed={s.armed} "
            f"wp_cur={s.mission_current_seq} wp_reached={s.mission_reached_seq} "
            f"alt={s.alt_rel_m if s.alt_rel_m is not None else 0.0:.1f} m"
        ),
    )
    print("AUTO mission completed: landed and disarmed.")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Bonus: Upload and fly an 80 m square as an AUTO mission."
    )
    parser.add_argument(
        "--connect",
        default=DEFAULT_CONNECTION,
        help=f"MAVLink connection string (default: {DEFAULT_CONNECTION})",
    )
    parser.add_argument(
        "--side",
        type=float,
        default=SQUARE_SIDE_M,
        help=f"Square side length in meters (default: {SQUARE_SIDE_M})",
    )
    args = parser.parse_args(argv)

    try:
        print(f"Connecting to {args.connect} ...")
        with Drone(args.connect) as drone:
            run_auto_mission(drone, side_m=args.side)
        return 0
    except DroneError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("ERROR: Interrupted by user.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
