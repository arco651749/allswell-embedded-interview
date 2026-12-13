"""Part 3 — Square mission with concurrent battery failsafe monitor and fault injection.

Runs the Part 2 square mission while concurrently monitoring SYS_STATUS battery
voltage on the same MAVLink connection. Roughly 20 seconds into the square
flight, injects a simulated low battery by setting SIM_BATT_VOLTAGE=10.5 via
the MAVLink parameter protocol and confirming via PARAM_VALUE. The failsafe
monitor catches voltage < 11.0 V, atomically blocks further goto commands,
commands RTL, and logs the full sequence until landing and disarm.
"""

from __future__ import annotations

import argparse
import sys
import threading
from datetime import datetime, timezone

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

from drone import (
    BatteryFailsafeMonitor,
    Drone,
    DroneError,
    MissionAbortedError,
    build_square_waypoints,
)
from part1_takeoff import DEFAULT_CONNECTION, TARGET_ALT_M, run_takeoff
from part2_square import CORNER_TOLERANCE_M, SQUARE_SIDE_M

MIN_BATTERY_V = 11.0
FAULT_PARAM_NAME = "SIM_BATT_VOLTAGE"
FAULT_VOLTAGE_V = 10.5
FAULT_DELAY_S = 20.0


def _ts() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def run_failsafe_demo(
    drone: Drone,
    side_m: float = SQUARE_SIDE_M,
    min_voltage_v: float = MIN_BATTERY_V,
    fault_delay_s: float = FAULT_DELAY_S,
    fault_voltage_v: float = FAULT_VOLTAGE_V,
    restore_param: bool = True,
) -> bool:
    """Run square mission with concurrent battery monitor and fault injection.

    Returns True if the mission was aborted by the battery failsafe as expected.
    """
    original_batt_v: float | None = None
    original_batt_type: int | None = None
    param_modified = False
    inject_cancel = threading.Event()
    inject_error: list[str] = []

    def log(tag: str, message: str) -> None:
        print(f"[{_ts()}] [{tag}] {message}", flush=True)

    def on_abort(ts: str, voltage_v: float, reason: str) -> None:
        print(
            f"[{ts}] [FAILSAFE] ABORT TRIGGERED: {reason}. "
            "Stopped goto commands and commanded RTL.",
            flush=True,
        )

    monitor = BatteryFailsafeMonitor(
        drone=drone,
        min_voltage_v=min_voltage_v,
        on_abort=on_abort,
    )

    def inject_fault_worker() -> None:
        nonlocal original_batt_v, original_batt_type, param_modified
        if inject_cancel.wait(timeout=fault_delay_s):
            return
        try:
            try:
                original_batt_v, original_batt_type = drone.get_param(
                    FAULT_PARAM_NAME, timeout=5.0
                )
            except DroneError:
                original_batt_v = None

            log(
                "FAULT-INJECT",
                f"Setting {FAULT_PARAM_NAME}={fault_voltage_v:.2f} V via MAVLink PARAM_SET ...",
            )
            confirmed = drone.set_param(
                FAULT_PARAM_NAME,
                fault_voltage_v,
                timeout=5.0,
            )
            param_modified = True
            log(
                "FAULT-INJECT",
                f"Confirmed {FAULT_PARAM_NAME}={confirmed:.2f} V via PARAM_VALUE.",
            )
        except DroneError as exc:
            inject_error.append(str(exc))
            log("FAULT-INJECT", f"ERROR: {exc}")

    injector_thread = threading.Thread(
        target=inject_fault_worker, name="fault-injector", daemon=True
    )

    try:
        log("MISSION", "Preparing vehicle and taking off to 15.0 m ...")
        takeoff_snap = run_takeoff(drone, target_alt_m=TARGET_ALT_M)
        assert takeoff_snap.lat is not None and takeoff_snap.lon is not None

        batt_v = drone.telemetry.battery_voltage_v
        batt_str = f"{batt_v:.2f} V" if batt_v is not None else "unknown"
        log(
            "MISSION",
            f"Starting {side_m:.0f} m square mission with battery failsafe "
            f"(current={batt_str}, threshold<{min_voltage_v:.1f} V).",
        )

        monitor.start()
        injector_thread.start()

        waypoints = build_square_waypoints(
            origin_lat=takeoff_snap.lat,
            origin_lon=takeoff_snap.lon,
            alt_m=TARGET_ALT_M,
            side_m=side_m,
        )

        aborted = False
        try:
            for idx, wp in enumerate(waypoints, start=1):
                log("MISSION", f"Leg {idx}/{len(waypoints)}: heading to {wp.name}")
                drone.fly_to(
                    wp,
                    tolerance_m=CORNER_TOLERANCE_M,
                    timeout=120.0,
                    on_progress=lambda s, dist, name=wp.name: log(
                        "MISSION",
                        f"{name} dist={dist:.1f} m  alt={s.alt_rel_m or 0.0:.1f} m  "
                        f"batt={s.battery_voltage_v:.2f} V"
                        if s.battery_voltage_v is not None
                        else f"{name} dist={dist:.1f} m  alt={s.alt_rel_m or 0.0:.1f} m",
                    ),
                    abort_aware=True,
                )
                log("MISSION", f"Reached {wp.name}.")
        except MissionAbortedError as exc:
            aborted = True
            log("MISSION", f"Mission loop halted due to failsafe: {exc}")

        inject_cancel.set()
        injector_thread.join(timeout=2.0)
        monitor.stop()

        if inject_error:
            raise DroneError(f"Fault injection failed: {inject_error[0]}")
        if monitor.error:
            raise DroneError(monitor.error)

        if not aborted:
            log("MISSION", "Square completed without failsafe trigger; commanding RTL ...")
        else:
            log("MISSION", "Waiting for RTL return, landing, and disarm ...")

        drone.rtl_and_wait(
            timeout=180.0,
            on_progress=lambda s: log(
                "RTL",
                f"mode={s.mode} armed={s.armed} "
                f"alt={s.alt_rel_m if s.alt_rel_m is not None else 0.0:.2f} m  "
                f"batt={s.battery_voltage_v:.2f} V"
                if s.battery_voltage_v is not None
                else f"mode={s.mode} armed={s.armed} alt={s.alt_rel_m or 0.0:.2f} m",
            ),
        )
        log("MISSION", "Vehicle landed and disarmed. Clean exit.")
        return aborted
    finally:
        inject_cancel.set()
        monitor.stop()
        if restore_param and param_modified and original_batt_v is not None:
            try:
                restored = drone.set_param(
                    FAULT_PARAM_NAME,
                    original_batt_v,
                    param_type=original_batt_type
                    if original_batt_type is not None
                    else 9,
                    timeout=5.0,
                )
                log(
                    "CLEANUP",
                    f"Restored {FAULT_PARAM_NAME}={restored:.2f} V for subsequent runs.",
                )
            except DroneError as exc:
                log("CLEANUP", f"Warning: could not restore {FAULT_PARAM_NAME}: {exc}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Part 3: Square mission with concurrent battery failsafe."
    )
    parser.add_argument(
        "--connect",
        default=DEFAULT_CONNECTION,
        help=f"MAVLink connection string (default: {DEFAULT_CONNECTION})",
    )
    parser.add_argument(
        "--inject-delay",
        type=float,
        default=FAULT_DELAY_S,
        help=f"Seconds into mission before setting {FAULT_PARAM_NAME}={FAULT_VOLTAGE_V} (default: {FAULT_DELAY_S})",
    )
    args = parser.parse_args(argv)

    try:
        print(f"Connecting to {args.connect} ...")
        with Drone(args.connect) as drone:
            aborted = run_failsafe_demo(drone, fault_delay_s=args.inject_delay)
            if not aborted:
                print(
                    "ERROR: Battery failsafe did not trigger during mission.",
                    file=sys.stderr,
                )
                return 1
        return 0
    except DroneError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("ERROR: Interrupted by user.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
