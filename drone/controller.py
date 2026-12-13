"""Thread-safe MAVLink drone controller for ArduCopter (pymavlink only).

Architecture:
- A single background RX thread exclusively reads from the pymavlink connection,
  because pymavlink's recv_match() is not thread-safe.
- Incoming telemetry updates a lock-protected TelemetrySnapshot and notifies a
  threading.Condition so callers wait event-driven without blind time.sleep().
- Protocol responses (COMMAND_ACK, PARAM_VALUE, MISSION_*) are routed to
  dedicated queues so concurrent telemetry monitoring never steals command ACKs.
- Outgoing packets are serialized with a TX lock; an atomic abort gate inside
  goto() guarantees zero position setpoints are transmitted after an abort.
"""

from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from typing import Callable

from pymavlink import mavutil

from .geo import Waypoint, haversine_m

# Position-only bitmask for SET_POSITION_TARGET_GLOBAL_INT:
# Ignore vx, vy, vz (bits 3-5), ax, ay, az (bits 6-8), yaw (bit 10), yaw_rate (bit 11).
# Bit 9 (FORCE_SET) remains 0.
POSITION_ONLY_TYPE_MASK = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)

# EKF_STATUS_REPORT bits required for GUIDED GPS flight in ArduCopter.
EKF_REQUIRED_FLAGS = (
    mavutil.mavlink.EKF_ATTITUDE
    | mavutil.mavlink.EKF_VELOCITY_HORIZ
    | mavutil.mavlink.EKF_VELOCITY_VERT
    | mavutil.mavlink.EKF_POS_HORIZ_ABS
    | mavutil.mavlink.EKF_POS_VERT_ABS
)
EKF_FORBIDDEN_FLAGS = mavutil.mavlink.EKF_CONST_POS_MODE

MAV_RESULT_NAMES = {
    mavutil.mavlink.MAV_RESULT_ACCEPTED: "ACCEPTED",
    mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED: "TEMPORARILY_REJECTED",
    mavutil.mavlink.MAV_RESULT_DENIED: "DENIED",
    mavutil.mavlink.MAV_RESULT_UNSUPPORTED: "UNSUPPORTED",
    mavutil.mavlink.MAV_RESULT_FAILED: "FAILED",
    mavutil.mavlink.MAV_RESULT_IN_PROGRESS: "IN_PROGRESS",
}

MAV_MISSION_RESULT_NAMES = {
    mavutil.mavlink.MAV_MISSION_ACCEPTED: "ACCEPTED",
    mavutil.mavlink.MAV_MISSION_ERROR: "ERROR",
    mavutil.mavlink.MAV_MISSION_UNSUPPORTED_FRAME: "UNSUPPORTED_FRAME",
    mavutil.mavlink.MAV_MISSION_UNSUPPORTED: "UNSUPPORTED",
    mavutil.mavlink.MAV_MISSION_NO_SPACE: "NO_SPACE",
    mavutil.mavlink.MAV_MISSION_INVALID: "INVALID",
    mavutil.mavlink.MAV_MISSION_INVALID_PARAM1: "INVALID_PARAM1",
    mavutil.mavlink.MAV_MISSION_INVALID_PARAM2: "INVALID_PARAM2",
    mavutil.mavlink.MAV_MISSION_INVALID_PARAM3: "INVALID_PARAM3",
    mavutil.mavlink.MAV_MISSION_INVALID_PARAM4: "INVALID_PARAM4",
    mavutil.mavlink.MAV_MISSION_INVALID_PARAM5_X: "INVALID_PARAM5_X",
    mavutil.mavlink.MAV_MISSION_INVALID_PARAM6_Y: "INVALID_PARAM6_Y",
    mavutil.mavlink.MAV_MISSION_INVALID_PARAM7: "INVALID_PARAM7",
    mavutil.mavlink.MAV_MISSION_INVALID_SEQUENCE: "INVALID_SEQUENCE",
    mavutil.mavlink.MAV_MISSION_DENIED: "DENIED",
}


class DroneError(Exception):
    """Raised when the drone rejects a command, enters a fault state, or times out."""


class MissionAbortedError(DroneError):
    """Raised when a concurrent safety monitor aborts the active mission."""


@dataclass(frozen=True)
class TelemetrySnapshot:
    """Point-in-time snapshot of vehicle telemetry."""

    mode: str = "UNKNOWN"
    armed: bool = False
    system_status: int = 0
    lat: float | None = None
    lon: float | None = None
    alt_rel_m: float | None = None
    ekf_flags: int | None = None
    gps_fix_type: int | None = None
    battery_voltage_v: float | None = None
    battery_remaining_pct: int | None = None
    mission_current_seq: int | None = None
    mission_reached_seq: int | None = None
    last_statustext: str = ""
    last_heartbeat_mono: float = 0.0
    last_pos_mono: float = 0.0
    last_sys_status_mono: float = 0.0
    seq: int = 0


@dataclass(frozen=True)
class MissionItemSpec:
    """Mission item descriptor for MAVLink Mission Protocol upload."""

    command: int
    frame: int
    lat: float = 0.0
    lon: float = 0.0
    alt_m: float = 0.0
    param1: float = 0.0
    param2: float = 0.0
    param3: float = 0.0
    param4: float = 0.0
    autocontinue: int = 1


def _decode_param_id(raw: str | bytes) -> str:
    if isinstance(raw, bytes):
        return raw.decode("ascii", errors="ignore").rstrip("\x00")
    return str(raw).rstrip("\x00")


def _utc_timestamp() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


class Drone:
    """Thread-safe MAVLink interface for ArduCopter."""

    def __init__(
        self,
        connection_string: str = "tcp:127.0.0.1:5760",
        heartbeat_timeout: float = 30.0,
        stream_rate_hz: int = 4,
        link_timeout: float = 10.0,
    ) -> None:
        self.connection_string = connection_string
        self.link_timeout = link_timeout

        try:
            self._conn = mavutil.mavlink_connection(
                connection_string,
                source_system=255,
                source_component=0,
            )
        except Exception as exc:
            raise DroneError(f"Failed to open MAVLink connection '{connection_string}': {exc}") from exc

        hb = self._conn.wait_heartbeat(timeout=heartbeat_timeout)
        if hb is None:
            self._conn.close()
            raise DroneError(
                f"No heartbeat received from '{connection_string}' within {heartbeat_timeout:.0f}s "
                "— is SITL running?"
            )

        self._tx_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._state_cond = threading.Condition()
        self._stop_event = threading.Event()
        self._abort_event = threading.Event()
        self._abort_reason: str = ""
        self._abort_timestamp: str = ""
        self._rx_error: str | None = None

        now = time.monotonic()
        self._state = TelemetrySnapshot(
            mode=mavutil.mode_string_v10(hb),
            armed=bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED),
            system_status=hb.system_status,
            last_heartbeat_mono=now,
            seq=1,
        )

        self._ack_queue: queue.Queue = queue.Queue()
        self._param_queue: queue.Queue = queue.Queue()
        self._mission_queue: queue.Queue = queue.Queue()

        with self._tx_lock:
            self._conn.mav.request_data_stream_send(
                self._conn.target_system,
                self._conn.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                stream_rate_hz,
                1,
            )

        self._rx_thread = threading.Thread(
            target=self._rx_loop, name="mavlink-rx", daemon=True
        )
        self._rx_thread.start()

    def __enter__(self) -> Drone:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        """Stop the background RX thread and close the MAVLink transport."""
        self._stop_event.set()
        with self._state_cond:
            self._state_cond.notify_all()
        if self._rx_thread.is_alive() and threading.current_thread() is not self._rx_thread:
            self._rx_thread.join(timeout=2.0)
        try:
            self._conn.close()
        except Exception:
            pass

    @property
    def telemetry(self) -> TelemetrySnapshot:
        """Return the latest telemetry snapshot."""
        with self._state_cond:
            return self._state

    @property
    def is_aborted(self) -> bool:
        return self._abort_event.is_set()

    @property
    def abort_reason(self) -> str:
        return self._abort_reason

    @property
    def abort_timestamp(self) -> str:
        return self._abort_timestamp

    def wait_telemetry_update(self, last_seq: int, timeout: float = 1.0) -> TelemetrySnapshot:
        """Block until telemetry sequence advances past last_seq, abort occurs, or timeout."""
        deadline = time.monotonic() + timeout
        with self._state_cond:
            while (
                self._state.seq <= last_seq
                and not self._stop_event.is_set()
                and not self._abort_event.is_set()
            ):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._state_cond.wait(timeout=remaining)
            return self._state

    def _rx_loop(self) -> None:
        """Single reader loop for all incoming MAVLink messages."""
        target_sys = self._conn.target_system
        while not self._stop_event.is_set():
            try:
                msg = self._conn.recv_match(blocking=True, timeout=0.2)
            except Exception as exc:
                if not self._stop_event.is_set():
                    with self._state_cond:
                        self._rx_error = f"MAVLink receive error: {exc}"
                        self._state_cond.notify_all()
                break

            if msg is None:
                continue

            mtype = msg.get_type()
            if mtype == "BAD_DATA":
                continue

            # Ignore messages from other MAVLink systems (e.g., an attached GCS).
            src_sys = msg.get_srcSystem()
            if src_sys != 0 and src_sys != target_sys:
                continue

            if mtype == "COMMAND_ACK":
                self._ack_queue.put(msg)
                continue
            if mtype == "PARAM_VALUE":
                self._param_queue.put(msg)
                continue
            if mtype in ("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"):
                self._mission_queue.put(msg)
                continue

            now = time.monotonic()
            with self._state_cond:
                s = self._state
                if mtype == "HEARTBEAT":
                    if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                        continue
                    self._state = replace(
                        s,
                        mode=mavutil.mode_string_v10(msg),
                        armed=bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED),
                        system_status=msg.system_status,
                        last_heartbeat_mono=now,
                        seq=s.seq + 1,
                    )
                elif mtype == "GLOBAL_POSITION_INT":
                    self._state = replace(
                        s,
                        lat=msg.lat / 1e7,
                        lon=msg.lon / 1e7,
                        alt_rel_m=msg.relative_alt / 1000.0,
                        last_pos_mono=now,
                        seq=s.seq + 1,
                    )
                elif mtype == "EKF_STATUS_REPORT":
                    self._state = replace(s, ekf_flags=int(msg.flags), seq=s.seq + 1)
                elif mtype == "GPS_RAW_INT":
                    self._state = replace(s, gps_fix_type=int(msg.fix_type), seq=s.seq + 1)
                elif mtype == "SYS_STATUS":
                    voltage_v = s.battery_voltage_v
                    if msg.voltage_battery != 0xFFFF and msg.voltage_battery > 0:
                        voltage_v = msg.voltage_battery / 1000.0
                    remaining_pct = s.battery_remaining_pct
                    if msg.battery_remaining >= 0:
                        remaining_pct = int(msg.battery_remaining)
                    self._state = replace(
                        s,
                        battery_voltage_v=voltage_v,
                        battery_remaining_pct=remaining_pct,
                        last_sys_status_mono=now,
                        seq=s.seq + 1,
                    )
                elif mtype == "STATUSTEXT":
                    text = (
                        msg.text.decode("ascii", errors="ignore")
                        if isinstance(msg.text, bytes)
                        else str(msg.text)
                    ).strip("\x00 ")
                    self._state = replace(s, last_statustext=text, seq=s.seq + 1)
                elif mtype == "MISSION_CURRENT":
                    self._state = replace(s, mission_current_seq=int(msg.seq), seq=s.seq + 1)
                elif mtype == "MISSION_ITEM_REACHED":
                    self._state = replace(s, mission_reached_seq=int(msg.seq), seq=s.seq + 1)
                else:
                    continue

                self._state_cond.notify_all()

    def _check_link_health_locked(self) -> None:
        if self._rx_error:
            raise DroneError(self._rx_error)
        if time.monotonic() - self._state.last_heartbeat_mono > self.link_timeout:
            raise DroneError(
                f"Telemetry link lost (no HEARTBEAT for >{self.link_timeout:.0f}s)"
            )

    def _wait_condition(
        self,
        predicate: Callable[[TelemetrySnapshot], bool],
        timeout: float,
        description: str,
        on_tick: Callable[[TelemetrySnapshot], None] | None = None,
        tick_interval_s: float = 1.0,
        abort_aware: bool = False,
    ) -> TelemetrySnapshot:
        """Wait until predicate(telemetry) holds, waking immediately on each RX update."""
        deadline = time.monotonic() + timeout
        last_tick = 0.0

        with self._state_cond:
            while True:
                self._check_link_health_locked()
                if abort_aware and self._abort_event.is_set():
                    raise MissionAbortedError(self._abort_reason)

                snap = self._state
                if predicate(snap):
                    return snap

                now = time.monotonic()
                if on_tick is not None and (now - last_tick) >= tick_interval_s:
                    last_tick = now
                    # Release lock while running user callback (which may log or re-send goto).
                    self._state_cond.release()
                    try:
                        on_tick(snap)
                    finally:
                        self._state_cond.acquire()
                    # Re-check immediately after callback in case state changed.
                    self._check_link_health_locked()
                    if abort_aware and self._abort_event.is_set():
                        raise MissionAbortedError(self._abort_reason)
                    if predicate(self._state):
                        return self._state

                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise DroneError(
                        f"Timed out after {timeout:.1f}s waiting for {description} "
                        f"(mode={self._state.mode}, armed={self._state.armed}, "
                        f"alt={self._state.alt_rel_m}, last_status='{self._state.last_statustext}')"
                    )

                wait_s = min(remaining, 0.25)
                if on_tick is not None:
                    until_next_tick = max(0.05, tick_interval_s - (time.monotonic() - last_tick))
                    wait_s = min(wait_s, until_next_tick)
                self._state_cond.wait(timeout=wait_s)

    @staticmethod
    def _drain_queue(q: queue.Queue) -> None:
        while True:
            try:
                q.get_nowait()
            except queue.Empty:
                break

    def _send_command_long(
        self,
        command: int,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = 0.0,
        p5: float = 0.0,
        p6: float = 0.0,
        p7: float = 0.0,
        ack_timeout: float = 5.0,
        label: str = "command",
    ) -> None:
        """Send COMMAND_LONG and wait for COMMAND_ACK == MAV_RESULT_ACCEPTED."""
        with self._cmd_lock:
            self._drain_queue(self._ack_queue)
            with self._tx_lock:
                self._conn.mav.command_long_send(
                    self._conn.target_system,
                    self._conn.target_component,
                    command,
                    0,  # confirmation
                    p1,
                    p2,
                    p3,
                    p4,
                    p5,
                    p6,
                    p7,
                )

            deadline = time.monotonic() + ack_timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise DroneError(f"Timed out waiting for COMMAND_ACK for {label}")
                try:
                    ack = self._ack_queue.get(timeout=remaining)
                except queue.Empty as exc:
                    raise DroneError(f"Timed out waiting for COMMAND_ACK for {label}") from exc

                if ack.command != command:
                    continue

                if ack.result == mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
                    continue

                if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    return

                result_name = MAV_RESULT_NAMES.get(ack.result, f"CODE_{ack.result}")
                status_hint = self.telemetry.last_statustext
                detail = f" (autopilot: '{status_hint}')" if status_hint else ""
                raise DroneError(f"{label} rejected with MAV_RESULT_{result_name}{detail}")

    # ------------------------------------------------------------------
    # Flight readiness & lifecycle commands
    # ------------------------------------------------------------------

    @staticmethod
    def is_ekf_ready(snap: TelemetrySnapshot) -> bool:
        """Return True when EKF flags, GPS fix, and global position allow GUIDED flight."""
        if snap.ekf_flags is None:
            return False
        if (snap.ekf_flags & EKF_REQUIRED_FLAGS) != EKF_REQUIRED_FLAGS:
            return False
        if (snap.ekf_flags & EKF_FORBIDDEN_FLAGS) != 0:
            return False
        if snap.lat is None or snap.lon is None or (snap.lat == 0.0 and snap.lon == 0.0):
            return False
        if snap.gps_fix_type is not None and snap.gps_fix_type < 3:
            return False
        if snap.system_status not in (
            mavutil.mavlink.MAV_STATE_STANDBY,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ):
            return False
        return True

    def wait_until_ready(
        self,
        timeout: float = 90.0,
        on_wait: Callable[[TelemetrySnapshot], None] | None = None,
    ) -> TelemetrySnapshot:
        """Block until EKF position estimate and autopilot state are ready for GUIDED flight."""
        return self._wait_condition(
            self.is_ekf_ready,
            timeout=timeout,
            description="EKF/GPS position estimate convergence",
            on_tick=on_tick_wrapper(on_wait),
            tick_interval_s=3.0,
        )

    def set_mode(self, mode_name: str, timeout: float = 10.0) -> None:
        """Switch flight mode and confirm via COMMAND_ACK and HEARTBEAT telemetry."""
        mapping = self._conn.mode_mapping()
        if not mapping or mode_name not in mapping:
            raise DroneError(f"Unknown flight mode '{mode_name}'")
        mode_id = mapping[mode_name]

        self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            p1=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            p2=float(mode_id),
            ack_timeout=min(5.0, timeout),
            label=f"set_mode({mode_name})",
        )
        self._wait_condition(
            lambda s: s.mode == mode_name,
            timeout=timeout,
            description=f"mode change to {mode_name}",
        )

    def arm(self, timeout: float = 30.0) -> None:
        """Arm motors and confirm via COMMAND_ACK and HEARTBEAT telemetry."""
        if self.telemetry.armed:
            return
        self._send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            p1=1.0,
            p2=0.0,
            ack_timeout=min(10.0, timeout),
            label="arm",
        )
        self._wait_condition(
            lambda s: s.armed,
            timeout=timeout,
            description="motor arming telemetry confirmation",
        )

    def takeoff(
        self,
        altitude_m: float,
        tolerance_m: float = 0.5,
        timeout: float = 60.0,
        on_progress: Callable[[TelemetrySnapshot], None] | None = None,
        abort_aware: bool = False,
    ) -> TelemetrySnapshot:
        """Command GUIDED takeoff and wait until within tolerance_m of target altitude."""
        if altitude_m <= 0:
            raise DroneError(f"Takeoff altitude must be positive, got {altitude_m}")

        snap = self.telemetry
        if snap.mode != "GUIDED":
            raise DroneError(f"Cannot take off in mode '{snap.mode}' (expected GUIDED)")
        if not snap.armed:
            raise DroneError("Cannot take off while disarmed")

        self._send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            p7=float(altitude_m),
            ack_timeout=10.0,
            label=f"takeoff({altitude_m}m)",
        )

        def reached_or_fault(s: TelemetrySnapshot) -> bool:
            if not s.armed:
                raise DroneError(
                    f"Drone disarmed unexpectedly during takeoff "
                    f"(alt={s.alt_rel_m}, status='{s.last_statustext}')"
                )
            if s.mode != "GUIDED":
                raise DroneError(f"Flight mode changed unexpectedly to '{s.mode}' during takeoff")
            return s.alt_rel_m is not None and abs(s.alt_rel_m - altitude_m) <= tolerance_m

        return self._wait_condition(
            reached_or_fault,
            timeout=timeout,
            description=f"takeoff to {altitude_m:.1f}m (±{tolerance_m:.1f}m)",
            on_tick=on_progress,
            tick_interval_s=1.0,
            abort_aware=abort_aware,
        )

    def goto(self, lat: float, lon: float, alt_m: float) -> None:
        """Send a GUIDED position setpoint, atomically blocked if mission is aborted."""
        with self._tx_lock:
            if self._abort_event.is_set():
                raise MissionAbortedError(self._abort_reason)
            self._conn.mav.set_position_target_global_int_send(
                0,  # time_boot_ms
                self._conn.target_system,
                self._conn.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                POSITION_ONLY_TYPE_MASK,
                int(round(lat * 1e7)),
                int(round(lon * 1e7)),
                float(alt_m),
                0.0,
                0.0,
                0.0,  # vx, vy, vz ignored
                0.0,
                0.0,
                0.0,  # afx, afy, afz ignored
                0.0,
                0.0,  # yaw, yaw_rate ignored
            )

    def fly_to(
        self,
        waypoint: Waypoint,
        tolerance_m: float = 2.0,
        timeout: float = 120.0,
        on_progress: Callable[[TelemetrySnapshot, float], None] | None = None,
        abort_aware: bool = False,
    ) -> TelemetrySnapshot:
        """Fly to waypoint in GUIDED mode until within tolerance_m horizontally."""
        self.goto(waypoint.lat, waypoint.lon, waypoint.alt_m)

        def arrived_or_fault(s: TelemetrySnapshot) -> bool:
            if not s.armed:
                raise DroneError("Drone disarmed unexpectedly while flying to waypoint")
            if s.mode != "GUIDED":
                if abort_aware and self._abort_event.is_set():
                    raise MissionAbortedError(self._abort_reason)
                raise DroneError(f"Flight mode changed unexpectedly to '{s.mode}' during goto")
            if s.lat is None or s.lon is None:
                return False
            return haversine_m(s.lat, s.lon, waypoint.lat, waypoint.lon) <= tolerance_m

        def tick(s: TelemetrySnapshot) -> None:
            # Re-send setpoint at 1 Hz to guard against dropped packets; goto() enforces abort gate.
            self.goto(waypoint.lat, waypoint.lon, waypoint.alt_m)
            if on_progress is not None and s.lat is not None and s.lon is not None:
                dist = haversine_m(s.lat, s.lon, waypoint.lat, waypoint.lon)
                on_progress(s, dist)

        return self._wait_condition(
            arrived_or_fault,
            timeout=timeout,
            description=f"arrival at {waypoint.name or 'waypoint'} (within {tolerance_m:.1f}m)",
            on_tick=tick,
            tick_interval_s=1.0,
            abort_aware=abort_aware,
        )

    def rtl_and_wait(
        self,
        timeout: float = 180.0,
        landed_alt_m: float = 0.5,
        on_progress: Callable[[TelemetrySnapshot], None] | None = None,
    ) -> TelemetrySnapshot:
        """Command RTL and block until the drone has landed and disarmed."""
        if self.telemetry.mode != "RTL":
            self.set_mode("RTL", timeout=10.0)

        return self._wait_condition(
            lambda s: (not s.armed) and (s.alt_rel_m is not None and s.alt_rel_m <= landed_alt_m),
            timeout=timeout,
            description="RTL landing and disarm",
            on_tick=on_progress,
            tick_interval_s=2.0,
            abort_aware=False,
        )

    def abort_and_rtl(self, reason: str) -> str:
        """Atomically block future goto commands, record abort reason, and command RTL."""
        with self._tx_lock:
            if self._abort_event.is_set():
                return self._abort_timestamp
            self._abort_timestamp = _utc_timestamp()
            self._abort_reason = reason
            self._abort_event.set()

        with self._state_cond:
            self._state_cond.notify_all()

        # Command RTL immediately (set_mode uses _cmd_lock and _tx_lock safely).
        self.set_mode("RTL", timeout=10.0)
        return self._abort_timestamp

    # ------------------------------------------------------------------
    # MAVLink Parameter Protocol
    # ------------------------------------------------------------------

    def get_param(self, param_id: str, timeout: float = 5.0) -> tuple[float, int]:
        """Read a parameter via PARAM_REQUEST_READ and confirm with PARAM_VALUE."""
        encoded = param_id.encode("ascii")
        if len(encoded) > 16:
            raise DroneError(f"MAVLink parameter name exceeds 16 bytes: '{param_id}'")

        with self._cmd_lock:
            self._drain_queue(self._param_queue)
            with self._tx_lock:
                self._conn.mav.param_request_read_send(
                    self._conn.target_system,
                    self._conn.target_component,
                    encoded,
                    -1,
                )

            deadline = time.monotonic() + timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise DroneError(f"Timed out reading parameter '{param_id}'")
                try:
                    msg = self._param_queue.get(timeout=remaining)
                except queue.Empty as exc:
                    raise DroneError(f"Timed out reading parameter '{param_id}'") from exc
                if _decode_param_id(msg.param_id) == param_id:
                    return float(msg.param_value), int(msg.param_type)

    def set_param(
        self,
        param_id: str,
        value: float,
        param_type: int = mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        timeout: float = 5.0,
        tolerance: float = 0.05,
    ) -> float:
        """Set a parameter via PARAM_SET and verify the autopilot echoes it in PARAM_VALUE."""
        encoded = param_id.encode("ascii")
        if len(encoded) > 16:
            raise DroneError(f"MAVLink parameter name exceeds 16 bytes: '{param_id}'")

        with self._cmd_lock:
            self._drain_queue(self._param_queue)
            with self._tx_lock:
                self._conn.mav.param_set_send(
                    self._conn.target_system,
                    self._conn.target_component,
                    encoded,
                    float(value),
                    param_type,
                )

            deadline = time.monotonic() + timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise DroneError(f"Timed out waiting for PARAM_VALUE confirming '{param_id}={value}'")
                try:
                    msg = self._param_queue.get(timeout=remaining)
                except queue.Empty as exc:
                    raise DroneError(
                        f"Timed out waiting for PARAM_VALUE confirming '{param_id}={value}'"
                    ) from exc

                if _decode_param_id(msg.param_id) != param_id:
                    continue

                actual = float(msg.param_value)
                if abs(actual - value) > tolerance:
                    raise DroneError(
                        f"Parameter '{param_id}' rejected or clamped: requested {value}, got {actual}"
                    )
                return actual

    # ------------------------------------------------------------------
    # MAVLink Mission Protocol (for Bonus AUTO mission)
    # ------------------------------------------------------------------

    def upload_mission(self, items: list[MissionItemSpec], timeout: float = 15.0) -> None:
        """Upload a complete AUTO mission using the MAVLink Mission Protocol handshake."""
        if not items:
            raise DroneError("Cannot upload an empty mission")

        with self._cmd_lock:
            self._drain_queue(self._mission_queue)

            # 1. Clear existing mission on the autopilot.
            with self._tx_lock:
                self._conn.mav.mission_clear_all_send(
                    self._conn.target_system,
                    self._conn.target_component,
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
            self._await_mission_ack(timeout=5.0, stage="clear mission")

            # 2. Announce mission item count.
            with self._tx_lock:
                self._conn.mav.mission_count_send(
                    self._conn.target_system,
                    self._conn.target_component,
                    len(items),
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )

            # 3. Serve requested items until final MISSION_ACK.
            deadline = time.monotonic() + timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise DroneError("Timed out during MAVLink mission upload handshake")
                try:
                    msg = self._mission_queue.get(timeout=remaining)
                except queue.Empty as exc:
                    raise DroneError("Timed out during MAVLink mission upload handshake") from exc

                mtype = msg.get_type()
                if mtype == "MISSION_ACK":
                    if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                        name = MAV_MISSION_RESULT_NAMES.get(msg.type, f"CODE_{msg.type}")
                        raise DroneError(f"Mission upload rejected: MAV_MISSION_{name}")
                    return

                if mtype in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                    seq = int(msg.seq)
                    if seq < 0 or seq >= len(items):
                        raise DroneError(f"Autopilot requested out-of-range mission seq {seq}")
                    item = items[seq]
                    with self._tx_lock:
                        self._conn.mav.mission_item_int_send(
                            self._conn.target_system,
                            self._conn.target_component,
                            seq,
                            item.frame,
                            item.command,
                            1 if seq == 0 else 0,  # current
                            item.autocontinue,
                            item.param1,
                            item.param2,
                            item.param3,
                            item.param4,
                            int(round(item.lat * 1e7)),
                            int(round(item.lon * 1e7)),
                            float(item.alt_m),
                            mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                        )

    def _await_mission_ack(self, timeout: float, stage: str) -> None:
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise DroneError(f"Timed out waiting for MISSION_ACK during {stage}")
            try:
                msg = self._mission_queue.get(timeout=remaining)
            except queue.Empty as exc:
                raise DroneError(f"Timed out waiting for MISSION_ACK during {stage}") from exc
            if msg.get_type() == "MISSION_ACK":
                if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    name = MAV_MISSION_RESULT_NAMES.get(msg.type, f"CODE_{msg.type}")
                    raise DroneError(f"MAV_MISSION_{name} during {stage}")
                return

    def start_auto_mission(self, timeout: float = 10.0) -> None:
        """Switch to AUTO mode and command mission start."""
        self.set_mode("AUTO", timeout=timeout)
        self._send_command_long(
            mavutil.mavlink.MAV_CMD_MISSION_START,
            ack_timeout=min(5.0, timeout),
            label="start_auto_mission",
        )

    def wait_landed_and_disarmed(
        self,
        timeout: float = 240.0,
        landed_alt_m: float = 0.5,
        on_progress: Callable[[TelemetrySnapshot], None] | None = None,
    ) -> TelemetrySnapshot:
        """Wait until the vehicle has landed and disarmed (used by AUTO mission)."""
        return self._wait_condition(
            lambda s: (not s.armed) and (s.alt_rel_m is not None and s.alt_rel_m <= landed_alt_m),
            timeout=timeout,
            description="landing and disarm",
            on_tick=on_progress,
            tick_interval_s=2.0,
        )


def on_tick_wrapper(
    fn: Callable[[TelemetrySnapshot], None] | None,
) -> Callable[[TelemetrySnapshot], None] | None:
    return fn
