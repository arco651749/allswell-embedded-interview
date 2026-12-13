"""Concurrent battery failsafe monitor sharing a single Drone connection."""

from __future__ import annotations

import threading
from typing import Callable

from .controller import Drone, DroneError, _utc_timestamp


class BatteryFailsafeMonitor:
    """Monitors SYS_STATUS battery voltage concurrently and triggers RTL on low voltage.

    Shares the parent Drone's single RX thread via wait_telemetry_update() so it
    never touches the underlying MAVLink socket directly and reacts immediately
    when a new SYS_STATUS packet arrives.
    """

    def __init__(
        self,
        drone: Drone,
        min_voltage_v: float = 11.0,
        on_abort: Callable[[str, float, str], None] | None = None,
    ) -> None:
        self._drone = drone
        self.min_voltage_v = min_voltage_v
        self._on_abort = on_abort
        self._stop_event = threading.Event()
        self._thread = threading.Thread(
            target=self._run, name="battery-failsafe", daemon=True
        )
        self.triggered: bool = False
        self.trigger_voltage_v: float | None = None
        self.trigger_timestamp: str = ""
        self.error: str | None = None

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=2.0)

    def _run(self) -> None:
        last_seq = 0
        while not self._stop_event.is_set() and not self._drone.is_aborted:
            snap = self._drone.wait_telemetry_update(last_seq, timeout=0.5)
            last_seq = snap.seq
            voltage = snap.battery_voltage_v
            if voltage is None:
                continue

            if voltage < self.min_voltage_v:
                reason = (
                    f"Battery voltage dropped to {voltage:.2f} V "
                    f"(threshold < {self.min_voltage_v:.1f} V)"
                )
                self.triggered = True
                self.trigger_voltage_v = voltage
                try:
                    ts = self._drone.abort_and_rtl(reason)
                except DroneError as exc:
                    ts = _utc_timestamp()
                    self.error = f"Failed to confirm RTL after battery failsafe: {exc}"
                self.trigger_timestamp = ts
                if self._on_abort is not None:
                    self._on_abort(ts, voltage, reason)
                return
