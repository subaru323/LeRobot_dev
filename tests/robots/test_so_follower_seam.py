"""wrist_roll through the 4095/0 seam (docs/LOG.md P-004), driven like dev_scripts/mirror_leader.py."""

import json
import threading
from contextlib import contextmanager
from unittest.mock import MagicMock, call, patch

import pytest

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from lerobot.robots.so_follower.seam_joint import SeamRange, velocity_command
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

# Values from dev_calibration/joint5_maxmin.json and follower_F.json (homed frame)
F_MIN, F_MAX, L_MIN, L_MAX = 2184, 1906, 1745, 1453
F_HOMING = 922


@pytest.fixture
def range_file(tmp_path):
    path = tmp_path / "joint5_maxmin.json"
    path.write_text(
        json.dumps({"id": 5, "min": {"L5": L_MIN, "F5": F_MIN}, "max": {"L5": L_MAX, "F5": F_MAX}})
    )
    return str(path)


def test_value_does_not_jump_at_the_seam(range_file):
    f = SeamRange(range_file, "F")
    assert f.to_value(F_MIN) == pytest.approx(-100)
    assert f.to_value(F_MAX) == pytest.approx(100)
    # 4095 and 0 are neighbours inside the range: the value moves by one tick, not by a full turn
    assert abs(f.to_value(0) - f.to_value(4095)) < 0.1


def test_leader_and_follower_ends_line_up(range_file):
    leader, follower = SeamRange(range_file, "L"), SeamRange(range_file, "F")
    assert leader.to_value(L_MIN) == pytest.approx(follower.to_value(F_MIN))
    assert leader.to_value(L_MAX) == pytest.approx(follower.to_value(F_MAX))


def test_velocity_command():
    span = 3818
    assert velocity_command(1000, 1005, span, kp=6, max_speed=3000, deadband=8) == 0  # inside the deadband
    assert velocity_command(1000, 900, span, kp=6, max_speed=3000, deadband=8) == 600
    assert (
        velocity_command(3800, 50, span, kp=6, max_speed=3000, deadband=8) == 3000
    )  # capped, along the range
    assert velocity_command(-50, 0, span, kp=6, max_speed=3000, deadband=8) == 0  # never outward past MIN
    assert velocity_command(span + 50, span, span, kp=6, max_speed=3000, deadband=8) == 0  # nor past MAX


def _make_bus(present_raw: dict, mode: int = 0) -> MagicMock:
    bus = MagicMock(name="FeetechBusMock")
    bus.is_connected = False
    bus.is_calibrated = True
    state = {"mode": mode}

    def _connect():
        bus.is_connected = True

    def _disconnect(_disable=True):
        bus.is_connected = False

    def _read(data_name, motor, **_kwargs):
        if data_name == "Operating_Mode":
            return state["mode"]
        if data_name == "Homing_Offset":
            return F_HOMING
        if data_name == "Present_Position":
            return present_raw["value"]
        raise AssertionError(data_name)

    def _sync_read(data_name, motors=None, **_kwargs):
        if motors == "wrist_roll":  # the seam code reads wrist_roll alone
            return {"wrist_roll": _read(data_name, motors)}
        return dict.fromkeys(bus.motors, 0.0)

    def _write(data_name, motor, value, **_kwargs):
        if state.get("flag"):  # the reply arrived but carries a status flag, as on the real arm
            raise RuntimeError(f"Failed to write '{data_name}' on id_=5. [RxPacketError] Overload error!")
        if data_name == "Operating_Mode":
            state["mode"] = value

    @contextmanager
    def _dummy_cm():
        yield

    bus.connect.side_effect = _connect
    bus.disconnect.side_effect = _disconnect
    bus.read.side_effect = _read
    bus.sync_read.side_effect = _sync_read
    bus.write.side_effect = _write
    bus.state = state
    bus.ping.return_value = 777
    bus.torque_disabled.side_effect = _dummy_cm
    return bus


@pytest.fixture
def make_follower(tmp_path):
    robots = []

    def _make(range_file=None, present_raw=None, mode=0, stop_after_s=0.3):
        present = {"value": 0} if present_raw is None else present_raw
        bus = _make_bus(present, mode)

        def _bus_side_effect(*_args, **kwargs):
            bus.motors = kwargs["motors"]
            return bus

        with patch("lerobot.robots.so_follower.so_follower.FeetechMotorsBus", side_effect=_bus_side_effect):
            cfg = SO101FollowerConfig(
                port="/dev/null",
                calibration_dir=tmp_path,
                wrist_roll_range_file=range_file,
                wrist_roll_stop_after_s=stop_after_s,
            )
            robot = SO101Follower(cfg)
        robots.append(robot)
        return robot, bus, present

    with (
        patch.object(SO101Follower, "configure", lambda self: None),
        patch("lerobot.robots.so_follower.so_follower.time.sleep"),
        patch("lerobot.robots.so_follower.so_follower.atexit.register"),
    ):
        yield _make
        for robot in robots:
            if robot.is_connected:
                robot.disconnect()


def _raw(homed: int) -> int:
    """Present_Position in speed mode ignores the homing offset."""
    return (homed + F_HOMING) % 4096


ACTION = {
    f"{m}.pos": 0.0
    for m in ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
}


def test_without_range_file_wrist_roll_uses_goal_position(make_follower):
    robot, bus, _ = make_follower()
    robot.connect()
    robot.send_action(ACTION)
    assert "wrist_roll" in bus.sync_write.call_args.args[1]


def test_connect_puts_wrist_roll_in_speed_mode(make_follower, range_file):
    robot, bus, _ = make_follower(range_file)
    robot.connect()
    assert call("Operating_Mode", "wrist_roll", 1, normalize=False) in bus.write.call_args_list
    assert bus.write.call_args_list[-1] == call("Torque_Enable", "wrist_roll", 1, normalize=False)


def test_send_action_drives_wrist_roll_by_speed(make_follower, range_file):
    robot, bus, present = make_follower(range_file, {"value": _raw(F_MIN)})
    robot.connect()
    sent = robot.send_action(ACTION)  # wrist_roll 0 = middle of the range, the follower is at MIN
    assert "wrist_roll" not in bus.sync_write.call_args.args[1]
    assert bus.write.call_args == call("Goal_Velocity", "wrist_roll", 3000, normalize=False)
    assert list(sent) == list(ACTION)
    assert sent["wrist_roll.pos"] == pytest.approx(0.0)


def test_send_action_turns_back_through_the_seam_not_the_gap(make_follower, range_file):
    # follower just past the seam (homed 100), goal just before it (homed 4000): short way, inside the range
    robot, bus, _ = make_follower(range_file, {"value": _raw(100)})
    robot.connect()
    goal = SeamRange(range_file, "F").to_value(4000)
    robot.send_action({**ACTION, "wrist_roll.pos": goal})
    speed = bus.write.call_args.args[2]
    assert speed < 0


def test_status_flag_does_not_stop_the_loop(make_follower, range_file, caplog):
    # the real arm replied with an error flag (e.g. overload) near the end of the range: keep driving
    robot, bus, _ = make_follower(range_file, {"value": _raw(F_MIN)})
    robot.connect()
    bus.state["flag"] = True
    robot.send_action(ACTION)
    robot.send_action(ACTION)
    robot.get_observation()
    assert bus.write.call_args == call("Goal_Velocity", "wrist_roll", 3000, normalize=False)
    assert [r.message for r in caplog.records].count(f"{robot}: wrist_roll reports Overload error!") == 1
    bus.state["flag"] = False


def test_observation_reads_wrist_roll_along_the_range(make_follower, range_file):
    robot, _, _ = make_follower(range_file, {"value": _raw(F_MAX)})
    robot.connect()
    assert robot.get_observation()["wrist_roll.pos"] == pytest.approx(100)


def test_disconnect_stops_and_returns_to_position_mode(make_follower, range_file):
    robot, bus, _ = make_follower(range_file, {"value": _raw(500)})
    robot.connect()
    bus.write.reset_mock()
    robot.disconnect()
    writes = bus.write.call_args_list
    assert writes[0] == call("Goal_Velocity", "wrist_roll", 0, normalize=False)
    assert call("Operating_Mode", "wrist_roll", 0, normalize=False) in writes
    assert writes[-1] == call("Goal_Position", "wrist_roll", 500, normalize=False)


def test_connect_stops_a_joint_left_in_speed_mode(make_follower, range_file):
    robot, bus, _ = make_follower(range_file, mode=1)
    robot.connect()
    writes = bus.write.call_args_list
    assert writes[0] == call("Goal_Velocity", "wrist_roll", 0, normalize=False)
    assert writes.index(call("Operating_Mode", "wrist_roll", 0, normalize=False)) < writes.index(
        call("Operating_Mode", "wrist_roll", 1, normalize=False)
    )


def test_leader_reads_wrist_roll_along_the_range(tmp_path, range_file):
    bus = _make_bus({"value": L_MAX})

    def _bus_side_effect(*_args, **kwargs):
        bus.motors = kwargs["motors"]
        return bus

    with (
        patch("lerobot.teleoperators.so_leader.so_leader.FeetechMotorsBus", side_effect=_bus_side_effect),
        patch.object(SO101Leader, "configure", lambda self: None),
    ):
        leader = SO101Leader(
            SO101LeaderConfig(port="/dev/null", calibration_dir=tmp_path, wrist_roll_range_file=range_file)
        )
        leader.connect()
        assert leader.get_action()["wrist_roll.pos"] == pytest.approx(100)
        leader.disconnect()


def _wait(seconds: float) -> None:
    """Really wait: time.sleep is patched in these tests."""
    threading.Event().wait(seconds)


def test_wrist_roll_stops_when_commands_pause(make_follower, range_file, caplog):
    # lerobot-record sends no command while it saves an episode: the wrist must not keep its speed
    caplog.set_level("INFO")
    robot, bus, _ = make_follower(range_file, {"value": _raw(F_MIN)}, stop_after_s=0.05)
    robot.connect()
    robot.send_action(ACTION)
    assert bus.write.call_args == call("Goal_Velocity", "wrist_roll", 3000, normalize=False)
    _wait(0.3)
    assert bus.write.call_args == call("Goal_Velocity", "wrist_roll", 0, normalize=False)
    assert any("wrist_roll stopped, no command for" in r.message for r in caplog.records)
    bus.write.reset_mock()
    _wait(0.2)
    assert not bus.write.called  # stops once, does not keep writing


def test_wrist_roll_keeps_its_speed_while_commands_arrive(make_follower, range_file):
    robot, bus, _ = make_follower(range_file, {"value": _raw(F_MIN)}, stop_after_s=1.0)
    robot.connect()
    for _ in range(5):
        robot.send_action(ACTION)
        _wait(0.05)
    assert bus.write.call_args == call("Goal_Velocity", "wrist_roll", 3000, normalize=False)


def test_disconnect_ends_the_watchdog(make_follower, range_file):
    robot, _, _ = make_follower(range_file, {"value": _raw(500)})
    robot.connect()
    watchdog = robot._seam_watchdog
    assert watchdog is not None and watchdog.is_alive()
    robot.disconnect()
    assert not watchdog.is_alive()


def test_disconnect_stops_the_wrist_after_ctrl_c_left_the_port_busy(make_follower, range_file):
    # Ctrl+C in the middle of a bus transfer leaves the port marked busy; the stop must still go out
    robot, bus, _ = make_follower(range_file, {"value": _raw(500)})
    robot.connect()
    bus.port_handler.is_using = True
    write = bus.write.side_effect

    def _write_when_free(data_name, motor, value, **kwargs):
        if bus.port_handler.is_using:
            raise ConnectionError(f"Failed to write '{data_name}' on id_=5 [TxRxResult] Port is in use!")
        return write(data_name, motor, value, **kwargs)

    bus.write.side_effect = _write_when_free
    bus.write.reset_mock()
    robot.disconnect()
    assert bus.write.call_args_list[0] == call("Goal_Velocity", "wrist_roll", 0, normalize=False)
    assert bus.port_handler.clearPort.called


def test_wrist_start_waits_until_the_wrist_motor_answers(make_follower, range_file):
    # on a low 5 V supply the wrist motor can restart when every joint switches torque on (2026-12-24)
    robot, bus, _ = make_follower(range_file, {"value": _raw(500)})
    answers = iter([None, None, None])
    bus.ping.side_effect = lambda *_a, **_k: next(answers, 777)
    robot.connect()
    assert bus.ping.call_count >= 4  # three unanswered pings, then the wrist starts
    assert call("Operating_Mode", "wrist_roll", 1, normalize=False) in bus.write.call_args_list
