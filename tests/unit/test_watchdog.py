"""Deadline monitoring, stalled work, late RPC returns and shutdown failures."""

import threading
import time

import pytest

from autonomy.interfaces import ControlPacket, Diagnostics
from autonomy.watchdog import WatchdogPacketActuator
from navigation_control.types import ControlCommand


class Clock:
    value = 100.0

    def __call__(self):
        return self.value


class Actuator:
    def __init__(self):
        self.stopped = threading.Event()
        self.calls = 0

    def stop(self):
        self.stopped.set()

    def apply_packet(self, packet, **kwargs):
        self.calls += 1
        return "ack"


def packet(expiry):
    return ControlPacket("e", 0, 0, 0.1, ControlCommand(0, 0.5, 0), Diagnostics(), expiry)


def dispatch(guard, expiry, clock):
    return guard.apply_packet(packet(expiry), episode_id="e", sim_time_s=0, clock=clock)


def test_timely_dispatch_arms_packet_expiry_and_next_cycle_cannot_extend_it():
    actuator, host = Actuator(), Clock()
    guard = WatchdogPacketActuator(actuator, timeout_s=0.1, clock=host)
    try:
        guard.begin_cycle()
        assert dispatch(guard, 100.5, host) == "ack"
        host.value = 100.45
        guard.begin_cycle()
        assert guard.status()["deadline_monotonic_s"] == 100.5
        host.value = 100.51
        with pytest.raises(TimeoutError):
            guard.check()
        assert actuator.stopped.wait(1)
        with pytest.raises(TimeoutError):
            guard.begin_cycle()
        with pytest.raises(TimeoutError):
            dispatch(guard, 101, host)
        assert actuator.calls == 1
    finally:
        guard.close()


def test_monitor_requests_stop_while_control_thread_is_stalled():
    actuator = Actuator()
    guard = WatchdogPacketActuator(actuator, timeout_s=0.03)
    try:
        guard.begin_cycle()
        # No heartbeat/check from the control thread: the monitor must act alone.
        assert actuator.stopped.wait(1), "Monitor never requested a stop"
        assert guard.status()["fault"] == "host_deadline_expired"
        with pytest.raises(TimeoutError):
            dispatch(guard, time.monotonic() + 0.5, time.monotonic)
        assert actuator.calls == 0
    finally:
        guard.close()


def test_expired_packet_between_cycles_trips_without_another_begin():
    actuator = Actuator()
    guard = WatchdogPacketActuator(actuator, timeout_s=0.5)
    try:
        guard.begin_cycle()
        dispatch(guard, time.monotonic() + 0.03, time.monotonic)
        assert actuator.stopped.wait(1)
        assert guard.status()["fault"] == "host_deadline_expired"
    finally:
        guard.close()


def test_stop_does_not_wait_for_a_stalled_dispatch_and_late_ack_is_rejected():
    actuator = Actuator()
    entered, release = threading.Event(), threading.Event()
    errors = []

    def blocked_dispatch(*args, **kwargs):
        actuator.calls += 1
        entered.set()
        if not release.wait(1):
            raise RuntimeError("Test did not release fake dispatch")
        return "late ack"

    actuator.apply_packet = blocked_dispatch
    guard = WatchdogPacketActuator(actuator, timeout_s=0.05)

    def run():
        try:
            guard.begin_cycle()
            dispatch(guard, time.monotonic() + 0.5, time.monotonic)
        except Exception as error:
            errors.append(error)

    worker = threading.Thread(target=run)
    worker.start()
    try:
        assert entered.wait(1)
        assert actuator.stopped.wait(1)  # Still blocked inside fake RPC.
        release.set()
        worker.join(1)
        assert not worker.is_alive()
        assert len(errors) == 1 and isinstance(errors[0], TimeoutError)
        with pytest.raises(TimeoutError):
            guard.begin_cycle()
        assert actuator.calls == 1
    finally:
        release.set()
        worker.join(1)
        guard.close()


def test_late_dispatch_cannot_extend_deadline_even_if_monitor_has_not_run():
    actuator, host = Actuator(), Clock()

    def late(*args, **kwargs):
        host.value += 0.2

    actuator.apply_packet = late
    guard = WatchdogPacketActuator(actuator, timeout_s=0.1, clock=host)
    try:
        guard.begin_cycle()
        with pytest.raises(TimeoutError):
            dispatch(guard, 101, host)
        assert actuator.stopped.is_set()
    finally:
        guard.close()


def test_dispatch_failure_latches_and_requests_stop():
    actuator = Actuator()

    def fail(*args, **kwargs):
        raise OSError("RPC failed")

    actuator.apply_packet = fail
    guard = WatchdogPacketActuator(actuator, timeout_s=0.5)
    try:
        guard.begin_cycle()
        with pytest.raises(OSError, match="RPC failed"):
            dispatch(guard, time.monotonic() + 0.5, time.monotonic)
        assert actuator.stopped.is_set() and guard.status()["fault"]
    finally:
        guard.close()


def test_unarmed_or_closed_monitor_never_dispatches():
    actuator = Actuator()
    guard = WatchdogPacketActuator(actuator, timeout_s=0.5)
    with pytest.raises(RuntimeError, match="Arm"):
        dispatch(guard, time.monotonic() + 0.5, time.monotonic)
    guard.close()
    with pytest.raises(RuntimeError, match="closed"):
        guard.begin_cycle()
    assert actuator.calls == 0


def test_stop_failures_remain_visible_and_shutdown_reports_them():
    actuator = Actuator()
    attempted = threading.Event()

    def fail():
        attempted.set()
        raise OSError("server unavailable")

    actuator.stop = fail
    guard = WatchdogPacketActuator(actuator, timeout_s=0.02)
    guard.begin_cycle()
    assert attempted.wait(1)
    with pytest.raises(RuntimeError, match="server unavailable"):
        guard.close()
    assert "OSError" in guard.status()["stop_error"]
    assert not guard.status()["physical_stop_verified"]


def test_blocking_stop_has_bounded_shutdown_wait():
    actuator = Actuator()
    entered, release = threading.Event(), threading.Event()

    def blocked_stop():
        entered.set()
        release.wait(1)

    actuator.stop = blocked_stop
    guard = WatchdogPacketActuator(actuator, timeout_s=0.02)
    guard.begin_cycle()
    try:
        assert entered.wait(1)
        with pytest.raises(TimeoutError, match="shutdown"):
            guard.close(timeout_s=0.01)
    finally:
        release.set()
        guard.close()


@pytest.mark.parametrize("value", [0, -1, True, float("nan"), float("inf")])
def test_invalid_intervals_rejected(value):
    with pytest.raises(ValueError):
        WatchdogPacketActuator(Actuator(), timeout_s=value)


def test_nonfinite_clock_trips_monitor_and_requests_stop():
    actuator, host = Actuator(), Clock()
    host.value = float("nan")
    guard = WatchdogPacketActuator(actuator, timeout_s=0.5, clock=host)
    try:
        assert actuator.stopped.wait(1)
        assert guard.status()["fault"] == "clock_failed:ValueError"
    finally:
        guard.close()


@pytest.mark.parametrize("expiry", [None, 99.0])
def test_missing_or_expired_packet_lease_never_reaches_dispatch(expiry):
    actuator, host = Actuator(), Clock()
    guard = WatchdogPacketActuator(actuator, timeout_s=0.5, clock=host)
    try:
        guard.begin_cycle()
        with pytest.raises(ValueError):
            dispatch(guard, expiry, host)
        assert actuator.calls == 0 and actuator.stopped.is_set()
    finally:
        guard.close()


def test_monitor_repeats_brake_requests_after_trip():
    actuator = Actuator()
    repeated = threading.Event()
    calls = []

    def stop():
        calls.append(threading.get_ident())
        if len(calls) >= 2:
            repeated.set()

    actuator.stop = stop
    guard = WatchdogPacketActuator(actuator, timeout_s=0.02, retry_s=0.01)
    try:
        guard.begin_cycle()
        assert repeated.wait(1)
        assert guard.status()["stop_requests"] >= 2
    finally:
        guard.close()
