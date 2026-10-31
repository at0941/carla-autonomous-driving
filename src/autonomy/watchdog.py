"""Best-effort host deadline monitor, independent of the control-loop thread.

This is not an external process or a hard real-time/server-side command lease.
It cannot overcome a frozen interpreter, unavailable server, or blocking stop.
"""

import math
import threading
import time


class WatchdogPacketActuator:
    """Latch deadlines and repeatedly request a stop from a monitor thread.

    begin_cycle bounds capture, logging and inference. Between cycles the last
    acknowledged packet's host expiry remains armed. Starting another cycle
    cannot extend that packet's lease. Only a timely completed dispatch can
    replace it. Once tripped, create a new monitor/episode to restart.

    The state lock is never held during actuator calls: a blocked dispatch must
    not prevent a brake request. An already in-flight RPC cannot be recalled;
    late returns trigger another stop and the monitor keeps requesting brakes.
    Remote call ordering and physical braking still require live validation.
    """

    def __init__(self, actuator, *, timeout_s, retry_s=0.02, clock=time.monotonic):
        for value in (timeout_s, retry_s):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value <= 0):
                raise ValueError("Watchdog intervals must be finite and positive")
        self.actuator, self.timeout_s, self.retry_s, self.clock = actuator, timeout_s, retry_s, clock
        self._condition = threading.Condition()
        self._deadline = None
        self._fault = None
        self._shutdown = False
        self._stop_requests = 0
        self._stop_error = None
        self._thread = threading.Thread(target=self._monitor, name="control-watchdog", daemon=True)
        self._thread.start()

    def _now(self):
        now = self.clock()
        if not math.isfinite(now) or now < 0:
            raise ValueError("Invalid watchdog host clock")
        return now

    def _trip_locked(self, reason):
        if self._fault is None:
            self._fault = reason
        self._condition.notify_all()

    def _check_locked(self, now):
        if self._shutdown:
            raise RuntimeError("Watchdog is closed")
        if self._deadline is not None and now >= self._deadline:
            self._trip_locked("host_deadline_expired")
        if self._fault is not None:
            raise TimeoutError(f"Watchdog latched: {self._fault}")

    def begin_cycle(self):
        with self._condition:
            now = self._now()
            self._check_locked(now)
            deadline = now + self.timeout_s
            self._deadline = deadline if self._deadline is None else min(self._deadline, deadline)
            self._condition.notify_all()

    def check(self):
        with self._condition:
            self._check_locked(self._now())
            if self._deadline is None:
                raise RuntimeError("Arm the watchdog before dispatch")

    def status(self):
        with self._condition:
            return {
                "fault": self._fault, "deadline_monotonic_s": self._deadline,
                "stop_requests": self._stop_requests, "stop_error": self._stop_error,
                "physical_stop_verified": False,
            }

    def _request_stop(self):
        # No state lock across a potentially blocking actuator call.
        with self._condition:
            self._stop_requests += 1
        try:
            self.actuator.stop()
        except Exception as error:
            with self._condition:
                self._stop_error = f"{type(error).__name__}: {error}"
            return error
        return None

    def _monitor(self):
        while True:
            with self._condition:
                try:
                    now = self._now()
                    if self._deadline is not None and now >= self._deadline:
                        self._trip_locked("host_deadline_expired")
                except Exception as error:
                    self._trip_locked(f"clock_failed:{type(error).__name__}")
                if self._fault is None and not self._shutdown:
                    wait = None if self._deadline is None else max(0, self._deadline - now)
                    self._condition.wait(wait)
                    continue
                shutdown = self._shutdown
            self._request_stop()
            if shutdown:
                return
            with self._condition:
                if not self._shutdown:
                    self._condition.wait(self.retry_s)

    def apply_packet(self, packet, *, episode_id, sim_time_s, clock):
        self.check()
        try:
            if packet.valid_until_monotonic_s is None:
                raise ValueError("Watchdog requires packet host expiry")
            if not packet.is_current(episode_id, sim_time_s, monotonic_s=clock()):
                raise ValueError("Command is not current at watchdog dispatch")
            result = self.actuator.apply_packet(
                packet, episode_id=episode_id, sim_time_s=sim_time_s, clock=clock
            )
            with self._condition:
                self._check_locked(self._now())
                if self._now() >= packet.valid_until_monotonic_s:
                    raise TimeoutError("Packet expired during dispatch")
                self._deadline = packet.valid_until_monotonic_s
                self._condition.notify_all()
            return result
        except Exception:
            self.stop()
            raise

    def stop(self):
        with self._condition:
            self._trip_locked("stop_requested")
        error = self._request_stop()
        if error is not None:
            raise error

    def close(self, timeout_s=1.0):
        """Request final stop and bound the wait for the monitor to exit."""
        if (isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float))
                or not math.isfinite(timeout_s) or timeout_s <= 0):
            raise ValueError("Positive finite shutdown timeout required")
        with self._condition:
            self._shutdown = True
            self._trip_locked("watchdog_closed")
        self._thread.join(timeout_s)
        if self._thread.is_alive():
            raise TimeoutError("Watchdog stop call did not finish during shutdown")
        if self._stop_error is not None:
            raise RuntimeError(f"Watchdog stop failed: {self._stop_error}")
