import json
import time
from contextlib import contextmanager
from typing import Any, Callable, Iterator

import pytest
from mavsdk.plugins.failure import FailureType, FailureUnit  # type: ignore
from mavsdk.plugins.shell import Device, Shell, ShellError, ShellResult  # type: ignore

from autopilot_tester import AutopilotTester

MAV_CMD_INJECT_FAILURE = 420
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAVLINK_MSG_ID_SYSTEM_TIME = 2
MAVLINK_MSG_ID_SCALED_IMU = 26
MESSAGE_INTERVAL_US = 100_000
STREAM_RATE_HZ = 50
STREAM_RATE_WINDOW_MS = 5_000
CLOCK_PROGRESS_MS = 1_000
WALL_TIMEOUT_S = 5.0


@contextmanager
def monitor_clock(tester: AutopilotTester) -> Iterator[Callable[..., None]]:
    latest_time_ms = 0

    def on_time(message: Any, _user_data: Any) -> None:
        nonlocal latest_time_ms
        latest_time_ms = int(json.loads(message.fields_json)["time_boot_ms"])

    def wait_for_clock_progress(wall_timeout_s: float = WALL_TIMEOUT_S) -> None:
        start_ms = latest_time_ms
        deadline = time.monotonic() + wall_timeout_s
        while latest_time_ms - start_ms < CLOCK_PROGRESS_MS and time.monotonic() < deadline:
            time.sleep(0.01)
        assert latest_time_ms - start_ms >= CLOCK_PROGRESS_MS, \
            "Simulated clock stalled at {} ms".format(latest_time_ms)

    handle = tester._mavlink_direct.subscribe_message("SYSTEM_TIME", on_time)
    try:
        tester.send_command_long(
            MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_SYSTEM_TIME, MESSAGE_INTERVAL_US)
        wait_for_clock_progress()
        yield wait_for_clock_progress
    finally:
        tester._mavlink_direct.unsubscribe_message(handle)


@pytest.mark.sih_lockstep
@pytest.mark.parametrize(
    "unit", [FailureUnit.SENSOR_ACCEL, FailureUnit.SENSOR_GYRO], ids=["accel", "gyro"])
def test_clock_progresses_through_imu_failure(tester: AutopilotTester, unit: FailureUnit) -> None:
    """Clock liveness must not depend on the IMU or estimator continuing to publish."""
    tester.set_param_int("SYS_FAILURE_EN", 1)
    if tester._param.get_param_int("EKF2_EN"):
        tester.wait_until_ready()
        tester.arm()
        tester.takeoff()
        tester.wait_until_hovering()

    with monitor_clock(tester) as wait_for_clock_progress:
        # Use the command helper's wall-time ACK deadline, independently of simulator time.
        for _ in range(3):
            tester.send_command_long(MAV_CMD_INJECT_FAILURE, int(unit), int(FailureType.OFF), 0)
            try:
                wait_for_clock_progress()
            finally:
                tester.send_command_long(MAV_CMD_INJECT_FAILURE, int(unit), int(FailureType.OK), 0)
            wait_for_clock_progress()


@pytest.mark.sih_lockstep
def test_clock_progresses_with_stopped_controller(tester: AutopilotTester) -> None:
    """The clock must keep progressing even when no controller produces actuator updates."""
    if tester._param.get_param_int("EKF2_EN"):
        tester.wait_until_ready()

    shell = Shell(tester._system)
    feedback = []

    def on_shell(received: Any, _user_data: Any) -> None:
        feedback.append(received.data)

    shell_handle = shell.subscribe_receive(on_shell)
    try:
        with monitor_clock(tester) as wait_for_clock_progress:
            try:
                try:
                    shell.send("mc_rate_control stop\nmc_rate_control status\n", Device.SHELL)
                except ShellError as error:
                    # The command can stop the clock before MAVLink sends its shell response.
                    assert error.result == ShellResult.NO_RESPONSE

                wait_for_clock_progress()
                wait_for_clock_progress()
                assert "not running" in "".join(feedback), "Rate controller did not stop"
            finally:
                shell.send("mc_rate_control start\n", Device.SHELL)

            wait_for_clock_progress()
    finally:
        shell.unsubscribe_receive(shell_handle)
        shell.destroy()


@pytest.mark.sih_lockstep
def test_clock_progresses_when_parameter_autosave_fails(tester: AutopilotTester) -> None:
    """Filesystem retries on a work queue must not wait for the clock they hold."""
    shell = Shell(tester._system)
    feedback = []
    handle = shell.subscribe_receive(lambda message, _: feedback.append(message.data))
    original_cruise = tester._param.get_param_float("MPC_XY_CRUISE")
    try:
        with monitor_clock(tester) as wait_for_clock_progress:
            # /dev/null is a file, so creating a child always fails without changing storage.
            shell.send("param select /dev/null/sih-test.bson\n", Device.SHELL)
            tester.set_param_float("MPC_XY_CRUISE", original_cruise + 1.0)
            try:
                # Include the initial autosave and all three delayed retries (two seconds apart).
                for _ in range(10):
                    wait_for_clock_progress()
                selected_file = "selected parameter default file /dev/null/sih-test.bson"
                assert selected_file in "".join(feedback)
            finally:
                shell.send("param select fs/parameters.bson\n", Device.SHELL)
                tester.set_param_float("MPC_XY_CRUISE", original_cruise)

            wait_for_clock_progress()
    finally:
        shell.unsubscribe_receive(handle)
        shell.destroy()


@pytest.mark.sih_mavlink_lockstep
def test_stream_keeps_its_rate_in_simulated_time(tester: AutopilotTester) -> None:
    """With PX4_SIM_MAVLINK_LOCKSTEP=1 a stream is sent when it is due in simulated time, so its
    rate does not depend on the simulation speed. Without it the main loop of MAVLink sends a
    stream at most once per pass in host time, which is about 40 Hz of simulated time at 10x."""
    times_ms = []

    def on_imu(message: Any, _user_data: Any) -> None:
        times_ms.append(int(json.loads(message.fields_json)["time_boot_ms"]))

    handle = tester._mavlink_direct.subscribe_message("SCALED_IMU", on_imu)
    try:
        tester.send_command_long(
            MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_SCALED_IMU, 1_000_000 // STREAM_RATE_HZ)
        # Let the new rate take effect, then look at a window of simulated time.
        tester.sleep_for(1)
        start = len(times_ms)
        deadline = time.monotonic() + 10 * WALL_TIMEOUT_S
        while (len(times_ms) <= start or times_ms[-1] - times_ms[start] < STREAM_RATE_WINDOW_MS) \
                and time.monotonic() < deadline:
            time.sleep(0.01)
    finally:
        tester._mavlink_direct.unsubscribe_message(handle)

    window = times_ms[start:]
    assert window and window[-1] - window[0] >= STREAM_RATE_WINDOW_MS, \
        "No {} ms of SCALED_IMU received".format(STREAM_RATE_WINDOW_MS)
    rate_hz = (len(window) - 1) * 1000.0 / (window[-1] - window[0])
    longest_gap_ms = max(b - a for a, b in zip(window, window[1:]))
    # With PX4_SIM_WQ_INLINE=1 every message is sent in the simulation step of its time. With work
    # queue threads the timer thread starts the sending, and simulated time does not wait for that
    # thread: on a busy host a message can be late by more than half an interval now and then, and
    # the stream then restarts its schedule from there.
    assert abs(rate_hz - STREAM_RATE_HZ) <= 0.05 * STREAM_RATE_HZ, \
        "SCALED_IMU at {:.1f} Hz of simulated time, expected {}".format(rate_hz, STREAM_RATE_HZ)
    assert longest_gap_ms <= 3 * 1000 / STREAM_RATE_HZ, \
        "{} ms of simulated time between two SCALED_IMU messages".format(longest_gap_ms)
