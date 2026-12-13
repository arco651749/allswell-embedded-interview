"""Part 1 — Arm and take off to 15 m in GUIDED mode.

Waits for GPS/EKF convergence, switches to GUIDED, arms motors, takes off to
15 m above home, prints altitude while climbing, and prints REACHED when
within 0.5 m of target.
"""

from __future__ import annotations

import argparse
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

from drone import Drone, DroneError, TelemetrySnapshot

DEFAULT_CONNECTION = "tcp:127.0.0.1:5760"
TARGET_ALT_M = 15.0
ALT_TOLERANCE_M = 0.5


def run_takeoff(
    drone: Drone,
    target_alt_m: float = TARGET_ALT_M,
    tolerance_m: float = ALT_TOLERANCE_M,
    ready_timeout: float = 90.0,
    takeoff_timeout: float = 60.0,
) -> TelemetrySnapshot:
    """Execute the full Part 1 readiness -> GUIDED -> arm -> takeoff sequence."""
    print("Waiting for EKF/GPS position estimate to converge ...")
    snap = drone.wait_until_ready(
        timeout=ready_timeout,
        on_wait=lambda s: print(
            f"  [wait] mode={s.mode} ekf_flags={s.ekf_flags} "
            f"gps_fix={s.gps_fix_type} status='{s.last_statustext}'"
        ),
    )
    print(
        f"Vehicle ready: lat={snap.lat:.6f} lon={snap.lon:.6f} "
        f"ekf_flags=0x{snap.ekf_flags:03x}"
    )

    print("Switching to GUIDED mode ...")
    drone.set_mode("GUIDED", timeout=10.0)
    print("Mode confirmed: GUIDED")

    print("Arming motors ...")
    drone.arm(timeout=30.0)
    print("Motors armed (ACK + telemetry confirmed).")

    print(f"Commanding takeoff to {target_alt_m:.1f} m ...")
    final_snap = drone.takeoff(
        altitude_m=target_alt_m,
        tolerance_m=tolerance_m,
        timeout=takeoff_timeout,
        on_progress=lambda s: print(
            f"  Climbing: alt={s.alt_rel_m if s.alt_rel_m is not None else 0.0:.2f} m "
            f"/ {target_alt_m:.1f} m"
        ),
    )
    print(f"  Altitude: {final_snap.alt_rel_m:.2f} m / {target_alt_m:.1f} m")
    print("REACHED")
    return final_snap


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Part 1: Arm and take off to 15 m.")
    parser.add_argument(
        "--connect",
        default=DEFAULT_CONNECTION,
        help=f"MAVLink connection string (default: {DEFAULT_CONNECTION})",
    )
    parser.add_argument(
        "--altitude",
        type=float,
        default=TARGET_ALT_M,
        help=f"Target takeoff altitude in meters (default: {TARGET_ALT_M})",
    )
    args = parser.parse_args(argv)

    try:
        print(f"Connecting to {args.connect} ...")
        with Drone(args.connect) as drone:
            run_takeoff(drone, target_alt_m=args.altitude)
        return 0
    except DroneError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("ERROR: Interrupted by user.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
