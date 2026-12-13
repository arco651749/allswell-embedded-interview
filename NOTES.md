# Engineering Notes

> **Language:** English | [繁體中文 (Traditional Chinese)](NOTES.zh-TW.md)

> [!IMPORTANT]
> **AI Authorship Disclosure:** This entire technical assessment — including the MAVLink controller architecture, Parts 1–3, the Bonus AUTO mission, automated `pytest` suite, live ArduCopter SITL verification runs, telemetry charts, and these engineering notes — was designed, implemented, and verified with **Gemini 4 Neon** (directed by Vinson Huang).

## Architecture & Concurrency (Part 3)

I chose a **single-reader RX thread + condition variable + protocol queues** architecture ([`drone/controller.py`](drone/controller.py)) rather than calling `recv_match()` from multiple threads or writing a monolithic polling loop:

```mermaid
flowchart LR
    SITL["ArduPilot SITL (TCP 5760)"] <-->|Single Socket| RX["RX Thread (_rx_loop)"]
    RX -->|Telemetry| State["TelemetrySnapshot + Condition"]
    RX -->|COMMAND_ACK| AckQ["ack_queue"]
    RX -->|PARAM_VALUE| ParamQ["param_queue"]
    RX -->|MISSION_*| MissQ["mission_queue"]

    State -->|Event Wakeup| Mission["Mission Thread (fly_to)"]
    State -->|Event Wakeup| Monitor["BatteryFailsafeMonitor (&lt;11.0V)"]
    Injector["Fault Injector (20s)"] -->|PARAM_SET 10.5V| TX["TX Lock + Atomic Abort Gate"]

    Mission -->|goto blocked if aborted| TX
    Monitor -->|abort_and_rtl| TX
    TX --> SITL
```

- **Socket safety:** `pymavlink`'s `mavfile.recv_match()` is not thread-safe. Dedicating one background RX thread to the socket prevents parser corruption and ensures a safety monitor never steals `COMMAND_ACK`, `PARAM_VALUE`, or `MISSION_*` replies from the mission thread.
- **Event-driven waiting (no blind `time.sleep`):** Incoming telemetry updates an immutable `TelemetrySnapshot` and broadcasts on a `threading.Condition`. Both mission legs (`fly_to`, `takeoff`, `rtl_and_wait`) and `BatteryFailsafeMonitor` wake immediately when new telemetry arrives, while enforcing heartbeat link-loss timeouts.
- **Atomic abort gate:** All outgoing packets acquire `_tx_lock`, and `goto()` checks `_abort_event` *inside* `_tx_lock`. Once `abort_and_rtl()` flips the abort flag under `_tx_lock`, zero `SET_POSITION_TARGET_GLOBAL_INT` frames can be transmitted after `RTL` is commanded — eliminating the race where a mission loop sends one final goto after a failsafe triggers.
- **Why threads over `asyncio`:** `pymavlink`'s transport is synchronous blocking I/O; wrapping it in `asyncio` still requires a dedicated reader thread/executor, adding complexity without removing thread synchronization.

## Live ArduCopter SITL Flight Verification

All four deliverables (`part1_takeoff.py`, `part2_square.py`, `part3_failsafe.py`, `bonus_auto_mission.py`) were verified end-to-end against live **ArduCopter 4.5 SITL** (CMAC Canberra, `--speedup 1`) and a 7-case `pytest` suite (`tests/test_geo.py`, `tests/test_missions.py`).

### Part 3 — Concurrent Battery Failsafe Abort (Live Telemetry)

Roughly 20 s into the square mission, `SIM_BATT_VOLTAGE=10.50 V` is injected via `PARAM_SET` and confirmed via `PARAM_VALUE`. Within **~187 ms**, `BatteryFailsafeMonitor` detects `< 11.0 V` from `SYS_STATUS`, halts `goto` transmission mid-Leg 2, and commands `RTL` to a safe landing and disarm:

![Part 3 Live Battery Failsafe Telemetry](docs/part3_failsafe_telemetry.svg)

### Bonus — 80 m Square AUTO Mission & RTL (Live Telemetry)

Uploaded via the MAVLink Mission Protocol (`MISSION_CLEAR_ALL` → `MISSION_COUNT` → `MISSION_REQUEST_INT` / `MISSION_ITEM_INT` → `MISSION_ACK`) and flown autonomously in `AUTO` mode:

![80 m Square AUTO Mission Live Telemetry](docs/auto_square_telemetry.svg)

## Protocol Details & Surprises

- **`SIM_BATT_VOLTAGE` is exactly 16 bytes:** MAVLink `param_id` fields are fixed 16-byte arrays. Because `"SIM_BATT_VOLTAGE"` fills all 16 bytes with no NUL terminator, decoding must strip `\x00` cleanly across both `bytes` and `str` representations, and `PARAM_VALUE` returns IEEE-754 `float32` (`MAV_PARAM_TYPE_REAL32`).
- **`SET_POSITION_TARGET_GLOBAL_INT` bitmask:** Bit 9 (`POSITION_TARGET_TYPEMASK_FORCE_SET`) must remain `0` when constructing a position-only mask (`0x0DF8`), otherwise velocity/acceleration ignore bits are misinterpreted as force setpoints.
- **EKF readiness (`EKF_STATUS_REPORT`):** Checking `EKF_ATTITUDE | EKF_VELOCITY_HORIZ | EKF_VELOCITY_VERT | EKF_POS_HORIZ_ABS | EKF_POS_VERT_ABS` *and* verifying `EKF_CONST_POS_MODE` is cleared (plus valid `GLOBAL_POSITION_INT` and `MAV_STATE_STANDBY`/`ACTIVE`) handles both cold SITL boot (~40–60 s) and warm restarts without guessing sleep durations.
- **AUTO Mission Protocol (Bonus):** ArduCopter reserves `seq=0` as a home placeholder and requires arming in an armable mode (e.g., `GUIDED`) before switching to `AUTO` and sending `MAV_CMD_MISSION_START`.

## What I'd Do Differently with More Time

1. **Per-message stream rates:** Replace `MAV_DATA_STREAM_ALL` with `MAV_CMD_SET_MESSAGE_INTERVAL` for deterministic bandwidth budgets on real telemetry radios.
2. **Voltage debouncing:** Require a short sustained window (e.g., 1–2 s or N consecutive `SYS_STATUS` samples `< 11.0 V`) so transient high-current climb sag on a real LiPo does not false-trigger RTL.
3. **GCS heartbeat & command retries:** Emit a 1 Hz GCS `HEARTBEAT` (needed when `FS_GCS_ENABLE > 0` on real aircraft) and add bounded retries on `MAV_RESULT_TEMPORARILY_REJECTED`.
4. **Structured logging & flight recorder:** Emit JSONL telemetry + command logs to simplify post-flight incident replay.

