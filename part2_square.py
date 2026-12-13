"""Part 2 — Take off to 15 m, fly an 80 m square, then RTL and wait for disarm."""

from __future__ import annotations

import argparse
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

from drone import Drone, DroneError, build_square_waypoints
from part1_takeoff import DEFAULT_CONNECTION, TARGET_ALT_M, run_takeoff

SQUARE_SIDE_M = 80.0
CORNER_TOLERANCE_M = 2.0


def run_square_mission(
    drone: Drone,
    target_alt_m: float = TARGET_ALT_M,
    side_m: float = SQUARE_SIDE_M,
    corner_tolerance_m: float = CORNER_TOLERANCE_M,
    abort_aware: bool = False,
) -> None:
    """Take off to target_alt_m and fly a 4-corner square returning to start."""
    takeoff_snap = run_takeoff(drone, target_alt_m=target_alt_m)
    assert takeoff_snap.lat is not None and takeoff_snap.lon is not None

    waypoints = build_square_waypoints(
        origin_lat=takeoff_snap.lat,
        origin_lon=takeoff_snap.lon,
        alt_m=target_alt_m,
        side_m=side_m,
    )
    print(f"Starting {side_m:.0f} m square pattern ({len(waypoints)} legs) ...")

    for idx, wp in enumerate(waypoints, start=1):
        print(
            f"Leg {idx}/{len(waypoints)}: flying to {wp.name} "
            f"({wp.lat:.6f}, {wp.lon:.6f}, {wp.alt_m:.1f} m)"
        )
        drone.fly_to(
            wp,
            tolerance_m=corner_tolerance_m,
            timeout=120.0,
            on_progress=lambda s, dist, name=wp.name: print(
                f"  [{name}] dist={dist:.1f} m  alt={s.alt_rel_m or 0.0:.1f} m"
            ),
            abort_aware=abort_aware,
        )
        print(f"  Reached {wp.name} (within {corner_tolerance_m:.1f} m).")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Part 2: Take off to 15 m, fly an 80 m square, then RTL."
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
            run_square_mission(drone, side_m=args.side)

            print("Square complete. Commanding RTL ...")
            drone.rtl_and_wait(
                timeout=180.0,
                on_progress=lambda s: print(
                    f"  [RTL] mode={s.mode} armed={s.armed} "
                    f"alt={s.alt_rel_m if s.alt_rel_m is not None else 0.0:.2f} m"
                ),
            )
            print("Landed and disarmed. Mission complete.")
        return 0
    except DroneError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("ERROR: Interrupted by user.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
