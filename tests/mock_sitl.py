"""Protocol-faithful ArduCopter MAVLink TCP simulator for automated testing.

Speaks genuine MAVLink v2 over a local TCP socket so Drone and CLI scripts
can be tested end-to-end without requiring Docker on the host machine.
"""

from __future__ import annotations

import math
import socket
import threading
import time
from dataclasses import dataclass

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from drone.geo import haversine_m, offset_latlon

HOME_LAT = -35.363261
HOME_LON = 149.165230

ARDUPILOT_MODES = {
    0: "STABILIZE",
    3: "AUTO",
    4: "GUIDED",
    6: "RTL",
    9: "LAND",
}


@dataclass
class RecordedGoto:
    mono_ts: float
    lat: float
    lon: float
    alt_m: float


class MockArduCopterSITL:
    """In-process TCP MAVLink server mimicking ArduCopter 4.5.7 SITL."""

    def __init__(
        self,
        ekf_ready_delay_s: float = 0.25,
        reject_arm: bool = False,
        horiz_speed_mps: float = 40.0,
        climb_speed_mps: float = 15.0,
        sim_batt_voltage: float = 12.6,
    ) -> None:
        self.ekf_ready_delay_s = ekf_ready_delay_s
        self.reject_arm = reject_arm
        self.horiz_speed_mps = horiz_speed_mps
        self.climb_speed_mps = climb_speed_mps

        self._server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server_sock.bind(("127.0.0.1", 0))
        self._server_sock.listen(1)
        self._server_sock.settimeout(0.2)
        self.port: int = self._server_sock.getsockname()[1]

        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._start_mono = time.monotonic()

        # Vehicle state
        self.mode_id: int = 0  # STABILIZE
        self.armed: bool = False
        self.lat: float = HOME_LAT
        self.lon: float = HOME_LON
        self.alt_rel_m: float = 0.0
        self.target_lat: float | None = None
        self.target_lon: float | None = None
        self.target_alt_m: float = 0.0
        self.params: dict[str, float] = {"SIM_BATT_VOLTAGE": sim_batt_voltage}

        # Mission protocol state
        self.mission_items: list[dict] = []
        self._expected_mission_count: int = 0
        self._mission_seq_active: int = 0
        self._auto_running: bool = False

        # Observability for assertions
        self.recorded_gotos: list[RecordedGoto] = []
        self.rtl_commanded_mono: float | None = None
        self.visited_positions: list[tuple[float, float]] = []

        self._thread = threading.Thread(target=self._serve, name="mock-sitl", daemon=True)

    @property
    def connection_string(self) -> str:
        return f"tcp:127.0.0.1:{self.port}"

    def start(self) -> MockArduCopterSITL:
        self._start_mono = time.monotonic()
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop_event.set()
        try:
            self._server_sock.close()
        except OSError:
            pass
        if self._thread.is_alive():
            self._thread.join(timeout=3.0)

    def __enter__(self) -> MockArduCopterSITL:
        return self.start()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()

    def _ekf_ready(self) -> bool:
        return (time.monotonic() - self._start_mono) >= self.ekf_ready_delay_s

    def _serve(self) -> None:
        client: socket.socket | None = None
        while not self._stop_event.is_set() and client is None:
            try:
                client, _ = self._server_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return

        if client is None:
            return

        client.settimeout(0.05)
        mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)

        def send_msg(msg) -> None:
            raw = msg.pack(mav)
            try:
                client.sendall(raw)
            except OSError:
                self._stop_event.set()

        last_step = time.monotonic()
        last_telem = 0.0

        try:
            while not self._stop_event.is_set():
                # 1. Read incoming MAVLink bytes
                try:
                    data = client.recv(4096)
                    if not data:
                        break
                    for byte in data:
                        parsed = mav.parse_char(bytes([byte]))
                        if parsed is not None:
                            self._handle_msg(parsed, mav, send_msg)
                except socket.timeout:
                    pass
                except OSError:
                    break

                # 2. Step physics
                now = time.monotonic()
                dt = min(0.1, max(0.0, now - last_step))
                last_step = now
                self._step_physics(dt, mav, send_msg)

                # 3. Emit telemetry at ~10 Hz for fast deterministic tests
                if now - last_telem >= 0.08:
                    last_telem = now
                    self._send_telemetry(mav, send_msg)
        finally:
            try:
                client.close()
            except OSError:
                pass

    def _step_physics(self, dt: float, mav: mavlink2.MAVLink, send_msg) -> None:
        with self._lock:
            if not self.armed:
                return

            mode_name = ARDUPILOT_MODES.get(self.mode_id, "STABILIZE")

            if mode_name == "AUTO" and self._auto_running and self.mission_items:
                if self._mission_seq_active >= len(self.mission_items):
                    return
                item = self.mission_items[self._mission_seq_active]
                cmd = item["command"]
                if cmd == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                    self.target_alt_m = item["alt"]
                    self._move_vertical(dt)
                    if abs(self.alt_rel_m - item["alt"]) <= 0.25:
                        send_msg(mav.mission_item_reached_encode(self._mission_seq_active))
                        self._mission_seq_active += 1
                elif cmd == mavutil.mavlink.MAV_CMD_NAV_WAYPOINT:
                    self.target_lat = item["lat"]
                    self.target_lon = item["lon"]
                    self.target_alt_m = item["alt"]
                    self._move_vertical(dt)
                    self._move_horizontal(dt)
                    if haversine_m(self.lat, self.lon, self.target_lat, self.target_lon) <= 1.0:
                        send_msg(mav.mission_item_reached_encode(self._mission_seq_active))
                        self._mission_seq_active += 1
                elif cmd == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                    self.mode_id = 6  # RTL
                    self._auto_running = False
                return

            if mode_name == "GUIDED":
                self._move_vertical(dt)
                if self.target_lat is not None and self.target_lon is not None:
                    self._move_horizontal(dt)
            elif mode_name == "RTL":
                dist_home = haversine_m(self.lat, self.lon, HOME_LAT, HOME_LON)
                if dist_home > 0.5:
                    self.target_lat = HOME_LAT
                    self.target_lon = HOME_LON
                    self._move_horizontal(dt)
                else:
                    self.target_alt_m = 0.0
                    self._move_vertical(dt)
                    if self.alt_rel_m <= 0.05:
                        self.alt_rel_m = 0.0
                        self.armed = False

    def _move_vertical(self, dt: float) -> None:
        diff = self.target_alt_m - self.alt_rel_m
        step = self.climb_speed_mps * dt
        if abs(diff) <= step:
            self.alt_rel_m = self.target_alt_m
        else:
            self.alt_rel_m += math.copysign(step, diff)

    def _move_horizontal(self, dt: float) -> None:
        if self.target_lat is None or self.target_lon is None:
            return
        dist = haversine_m(self.lat, self.lon, self.target_lat, self.target_lon)
        step = self.horiz_speed_mps * dt
        if dist <= step or dist < 1e-6:
            self.lat = self.target_lat
            self.lon = self.target_lon
        else:
            # Linear interpolation in local tangent frame
            frac = step / dist
            self.lat += (self.target_lat - self.lat) * frac
            self.lon += (self.target_lon - self.lon) * frac
        self.visited_positions.append((self.lat, self.lon))

    def _send_telemetry(self, mav: mavlink2.MAVLink, send_msg) -> None:
        ekf_ok = self._ekf_ready()
        with self._lock:
            base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if self.armed:
                base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            sys_status = (
                mavutil.mavlink.MAV_STATE_ACTIVE
                if self.armed
                else (
                    mavutil.mavlink.MAV_STATE_STANDBY
                    if ekf_ok
                    else mavutil.mavlink.MAV_STATE_CALIBRATING
                )
            )
            mode_id = self.mode_id
            lat, lon, alt_rel = self.lat, self.lon, self.alt_rel_m
            batt_v = self.params.get("SIM_BATT_VOLTAGE", 12.6)
            # Small realistic voltage sag when armed/flying
            if self.armed:
                batt_v -= 0.05
            mission_seq = self._mission_seq_active

        send_msg(
            mav.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode,
                mode_id,
                sys_status,
            )
        )

        ekf_flags = (
            (
                mavutil.mavlink.EKF_ATTITUDE
                | mavutil.mavlink.EKF_VELOCITY_HORIZ
                | mavutil.mavlink.EKF_VELOCITY_VERT
                | mavutil.mavlink.EKF_POS_HORIZ_REL
                | mavutil.mavlink.EKF_POS_HORIZ_ABS
                | mavutil.mavlink.EKF_POS_VERT_ABS
            )
            if ekf_ok
            else (mavutil.mavlink.EKF_ATTITUDE | mavutil.mavlink.EKF_CONST_POS_MODE)
        )
        send_msg(mav.ekf_status_report_encode(ekf_flags, 0.0, 0.0, 0.0, 0.0, 0.0))

        send_msg(
            mav.gps_raw_int_encode(
                0,
                3 if ekf_ok else 0,
                int(round(lat * 1e7)) if ekf_ok else 0,
                int(round(lon * 1e7)) if ekf_ok else 0,
                584000,
                100,
                100,
                0,
                0,
                10 if ekf_ok else 0,
            )
        )

        send_msg(
            mav.global_position_int_encode(
                int((time.monotonic() - self._start_mono) * 1000),
                int(round(lat * 1e7)) if ekf_ok else 0,
                int(round(lon * 1e7)) if ekf_ok else 0,
                int(round((584.0 + alt_rel) * 1000)),
                int(round(alt_rel * 1000)),
                0,
                0,
                0,
                0,
            )
        )

        send_msg(
            mav.sys_status_encode(
                0,
                0,
                0,
                100,
                int(round(batt_v * 1000)),
                1000,
                80,
                0,
                0,
                0,
                0,
                0,
                0,
            )
        )

        if self._auto_running:
            send_msg(mav.mission_current_encode(mission_seq))

    def _handle_msg(self, msg, mav: mavlink2.MAVLink, send_msg) -> None:
        mtype = msg.get_type()
        if mtype == "COMMAND_LONG":
            cmd = msg.command
            if cmd == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                new_mode = int(msg.param2)
                if new_mode in ARDUPILOT_MODES:
                    with self._lock:
                        self.mode_id = new_mode
                        if ARDUPILOT_MODES[new_mode] == "RTL":
                            self.rtl_commanded_mono = time.monotonic()
                    send_msg(mav.command_ack_encode(cmd, mavutil.mavlink.MAV_RESULT_ACCEPTED))
                else:
                    send_msg(mav.command_ack_encode(cmd, mavutil.mavlink.MAV_RESULT_UNSUPPORTED))
            elif cmd == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                want_arm = msg.param1 >= 0.5
                if want_arm and (self.reject_arm or not self._ekf_ready()):
                    send_msg(
                        mav.statustext_encode(
                            mavutil.mavlink.MAV_SEVERITY_CRITICAL,
                            b"PreArm: Need Position Estimate",
                        )
                    )
                    send_msg(mav.command_ack_encode(cmd, mavutil.mavlink.MAV_RESULT_FAILED))
                else:
                    with self._lock:
                        self.armed = want_arm
                    send_msg(mav.command_ack_encode(cmd, mavutil.mavlink.MAV_RESULT_ACCEPTED))
            elif cmd == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                with self._lock:
                    if self.armed and ARDUPILOT_MODES.get(self.mode_id) == "GUIDED":
                        self.target_alt_m = float(msg.param7)
                        result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                    else:
                        result = mavutil.mavlink.MAV_RESULT_FAILED
                send_msg(mav.command_ack_encode(cmd, result))
            elif cmd == mavutil.mavlink.MAV_CMD_MISSION_START:
                with self._lock:
                    if self.armed and self.mission_items:
                        self._mission_seq_active = 1 if len(self.mission_items) > 1 else 0
                        self._auto_running = True
                        result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                    else:
                        result = mavutil.mavlink.MAV_RESULT_FAILED
                send_msg(mav.command_ack_encode(cmd, result))
            else:
                send_msg(mav.command_ack_encode(cmd, mavutil.mavlink.MAV_RESULT_ACCEPTED))

        elif mtype == "SET_POSITION_TARGET_GLOBAL_INT":
            now = time.monotonic()
            with self._lock:
                lat = msg.lat_int / 1e7
                lon = msg.lon_int / 1e7
                alt = float(msg.alt)
                self.recorded_gotos.append(RecordedGoto(now, lat, lon, alt))
                if ARDUPILOT_MODES.get(self.mode_id) == "GUIDED":
                    self.target_lat = lat
                    self.target_lon = lon
                    self.target_alt_m = alt

        elif mtype == "PARAM_REQUEST_READ":
            name = (
                msg.param_id.decode("ascii", errors="ignore")
                if isinstance(msg.param_id, bytes)
                else str(msg.param_id)
            ).rstrip("\x00")
            with self._lock:
                val = self.params.get(name, 0.0)
            send_msg(
                mav.param_value_encode(
                    name.encode("ascii"),
                    float(val),
                    mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                    len(self.params),
                    0,
                )
            )

        elif mtype == "PARAM_SET":
            name = (
                msg.param_id.decode("ascii", errors="ignore")
                if isinstance(msg.param_id, bytes)
                else str(msg.param_id)
            ).rstrip("\x00")
            with self._lock:
                self.params[name] = float(msg.param_value)
                val = self.params[name]
            send_msg(
                mav.param_value_encode(
                    name.encode("ascii"),
                    float(val),
                    mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                    len(self.params),
                    0,
                )
            )

        elif mtype == "MISSION_CLEAR_ALL":
            with self._lock:
                self.mission_items.clear()
                self._expected_mission_count = 0
                self._auto_running = False
            send_msg(mav.mission_ack_encode(255, 0, mavutil.mavlink.MAV_MISSION_ACCEPTED))

        elif mtype == "MISSION_COUNT":
            with self._lock:
                self.mission_items = []
                self._expected_mission_count = int(msg.count)
            if self._expected_mission_count > 0:
                send_msg(mav.mission_request_int_encode(255, 0, 0))
            else:
                send_msg(mav.mission_ack_encode(255, 0, mavutil.mavlink.MAV_MISSION_ACCEPTED))

        elif mtype == "MISSION_ITEM_INT":
            with self._lock:
                self.mission_items.append(
                    {
                        "seq": int(msg.seq),
                        "command": int(msg.command),
                        "lat": msg.x / 1e7,
                        "lon": msg.y / 1e7,
                        "alt": float(msg.z),
                    }
                )
                next_seq = len(self.mission_items)
                done = next_seq >= self._expected_mission_count
            if done:
                send_msg(mav.mission_ack_encode(255, 0, mavutil.mavlink.MAV_MISSION_ACCEPTED))
            else:
                send_msg(mav.mission_request_int_encode(255, 0, next_seq))
