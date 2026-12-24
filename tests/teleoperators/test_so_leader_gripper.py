"""Leader gripper read along its measured range (dev_calibration/joint6_range.json), like the team app's mirror."""

import json
from contextlib import contextmanager
from unittest.mock import MagicMock, patch

import pytest

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

# Values from dev_calibration/joint6_range.json (2026-12-18)
L6_MIN, L6_MAX = 1049, 1521


@pytest.fixture
def gripper_file(tmp_path):
    path = tmp_path / "joint6_range.json"
    path.write_text(
        json.dumps({"id": 6, "min": {"L6": L6_MIN, "F6": 1957}, "max": {"L6": L6_MAX, "F6": 3428}})
    )
    return str(path)


def _leader(tmp_path, raw_gripper, gripper_file=None):
    bus = MagicMock(name="FeetechBusMock")
    bus.is_connected = False
    bus.is_calibrated = True

    def _connect():
        bus.is_connected = True

    def _disconnect(_disable=True):
        bus.is_connected = False

    def _sync_read(data_name, motors=None, normalize=True, **_kwargs):
        if motors == "gripper":
            assert not normalize  # the raw ticks, not the calibrated value
            return {"gripper": raw_gripper}
        return dict.fromkeys(bus.motors, 0.0)

    @contextmanager
    def _dummy_cm():
        yield

    bus.connect.side_effect = _connect
    bus.disconnect.side_effect = _disconnect
    bus.sync_read.side_effect = _sync_read
    bus.torque_disabled.side_effect = _dummy_cm

    def _bus_side_effect(*_args, **kwargs):
        bus.motors = kwargs["motors"]
        return bus

    with (
        patch("lerobot.teleoperators.so_leader.so_leader.FeetechMotorsBus", side_effect=_bus_side_effect),
        patch.object(SO101Leader, "configure", lambda self: None),
    ):
        leader = SO101Leader(
            SO101LeaderConfig(port="/dev/null", calibration_dir=tmp_path, gripper_range_file=gripper_file)
        )
    leader.connect()
    return leader


@pytest.mark.parametrize(
    "raw, expected",
    [(L6_MIN, 0.0), (L6_MAX, 100.0), ((L6_MIN + L6_MAX) // 2, 50.0), (900, 0.0), (2322, 100.0)],
)
def test_gripper_follows_the_measured_range(tmp_path, gripper_file, raw, expected):
    leader = _leader(tmp_path, raw, gripper_file)
    assert leader.get_action()["gripper.pos"] == pytest.approx(expected, abs=0.2)
    leader.disconnect()


def test_without_the_file_the_calibrated_value_is_kept(tmp_path):
    leader = _leader(tmp_path, L6_MAX)
    assert leader.get_action()["gripper.pos"] == 0.0  # the bus's calibrated value, not re-read
    leader.disconnect()


def test_a_reversed_range_is_refused(tmp_path):
    path = tmp_path / "bad.json"
    path.write_text(json.dumps({"min": {"L6": 1521}, "max": {"L6": 1049}}))
    with (
        patch("lerobot.teleoperators.so_leader.so_leader.FeetechMotorsBus"),
        pytest.raises(ValueError, match="L6 max"),
    ):
        SO101Leader(
            SO101LeaderConfig(port="/dev/null", calibration_dir=tmp_path, gripper_range_file=str(path))
        )
