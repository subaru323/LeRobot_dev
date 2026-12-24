#!/usr/bin/env python

# Copyright 2026 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import atexit
import contextlib
import logging
import threading
import time
from functools import cached_property

from lerobot.cameras import DepthCamera, make_cameras_from_configs
from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import (
    FeetechMotorsBus,
    OperatingMode,
)
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from ..robot import Robot
from ..utils import ensure_safe_goal_position
from .config_so_follower import SOFollowerRobotConfig
from .seam_joint import TURN, SeamRange, velocity_command

logger = logging.getLogger(__name__)

_HOMING_POSITION_DIAGRAM = r"""
       ╭─────┬────────────────────┬──────╮ ◉╲═════╗   ← moveable claw
       │     │      forearm       │  ▤▤  │╤══╲════╝   ← fixed claw
       ╰┬───┬┴────────────────────┴──────┴┴═══════╝
        │   │
        │   │
        │   │
        │   │   upper arm
        │   │
        │   │
        │   │
   ╭────┴───┴────╮
   │   base ◉    │
   ╰──┬───────┬──╯
  ╭───┴───────┴───╮
  │▓▓▓ C-clamp ▓▓▓│
  ╰───────────────╯
 ═══════════════════════════════════════════════════
                table edge
"""


class SOFollower(Robot):
    """
    Generic SO follower base implementing common functionality for SO-100/101/10X.
    Designed to be subclassed with a per-hardware-model `config_class` and `name`.
    """

    config_class = SOFollowerRobotConfig
    name = "so_follower"
    supports_position_hold = True

    def __init__(self, config: SOFollowerRobotConfig):
        super().__init__(config)
        self.config = config
        # choose normalization mode depending on config if available
        norm_mode_body = MotorNormMode.DEGREES if config.use_degrees else MotorNormMode.RANGE_M100_100
        self.bus = FeetechMotorsBus(
            port=self.config.port,
            motors={
                "shoulder_pan": Motor(1, "sts3215", norm_mode_body),
                "shoulder_lift": Motor(2, "sts3215", norm_mode_body),
                "elbow_flex": Motor(3, "sts3215", norm_mode_body),
                "wrist_flex": Motor(4, "sts3215", norm_mode_body),
                "wrist_roll": Motor(5, "sts3215", norm_mode_body),
                "gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
            },
            calibration=self.calibration,
        )
        self.cameras = make_cameras_from_configs(config.cameras)
        # wrist_roll through the 4095/0 seam (docs/LOG.md P-004), driven like dev_scripts/mirror_leader.py
        self.seam = SeamRange(config.wrist_roll_range_file, "F") if config.wrist_roll_range_file else None
        self._seam_homing = 0
        self._seam_flag = ""
        # a watchdog thread stops wrist_roll when commands pause; it and the control loop share the bus
        self._seam_lock = threading.Lock()
        self._seam_last_drive = 0.0
        self._seam_moving = False
        self._seam_watch_end = threading.Event()
        self._seam_watchdog: threading.Thread | None = None

    @property
    def _motors_ft(self) -> dict[str, type]:
        return {f"{motor}.pos": float for motor in self.bus.motors}

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        features: dict[str, tuple] = {}
        for cam_key, cam in self.cameras.items():
            if getattr(cam, "use_rgb", True):
                features[cam_key] = (cam.height, cam.width, 3)
            # Same predicate as get_observation(), so the two key sets always agree.
            if isinstance(cam, DepthCamera) and cam.use_depth:
                features[f"{cam_key}_depth"] = (cam.height, cam.width, 1)
        return features

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._motors_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._motors_ft

    @property
    def is_connected(self) -> bool:
        return self.bus.is_connected and all(cam.is_connected for cam in self.cameras.values())

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        """
        We assume that at connection time, arm is in a rest position,
        and torque can be safely disabled to run calibration.
        """

        self.bus.connect()
        if not self.is_calibrated and calibrate:
            logger.info(
                "Mismatch between calibration values in the motor and the calibration file or no calibration file found"
            )
            self.calibrate()

        for cam in self.cameras.values():
            cam.connect()

        if self.seam:
            self._seam_stop_leftover()
        self.configure()
        if self.seam:
            self._seam_start()
        logger.info(f"{self} connected.")

    @property
    def is_calibrated(self) -> bool:
        return self.bus.is_calibrated

    def calibrate(self) -> None:
        if self.calibration:
            # Calibration file exists, ask user whether to use it or run new calibration
            user_input = input(
                f"Press ENTER to use provided calibration file associated with the id {self.id}, or type 'c' and press ENTER to run calibration: "
            )
            if user_input.strip().lower() != "c":
                logger.info(f"Writing calibration file associated with the id {self.id} to the motors")
                self.bus.write_calibration(self.calibration)
                return

        logger.info(f"\nRunning calibration of {self}")
        self.bus.disable_torque()
        for motor in self.bus.motors:
            self.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

        print(_HOMING_POSITION_DIAGRAM)
        print("Video walkthrough: https://huggingface.co/docs/lerobot/main/en/so101#calibration-video")
        input(f"Move {self} to the middle of its range of motion (shown above) and press ENTER....")
        homing_offsets = self.bus.set_half_turn_homings()

        # Attempt to call record_ranges_of_motion with a reduced motor set when appropriate.
        full_turn_motor = "wrist_roll"
        unknown_range_motors = [motor for motor in self.bus.motors if motor != full_turn_motor]
        print(
            f"Move all joints except '{full_turn_motor}' sequentially through their "
            "entire ranges of motion.\nRecording positions. Press ENTER to stop..."
        )
        range_mins, range_maxes = self.bus.record_ranges_of_motion(unknown_range_motors)
        range_mins[full_turn_motor] = 0
        range_maxes[full_turn_motor] = 4095

        self.calibration = {}
        for motor, m in self.bus.motors.items():
            self.calibration[motor] = MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=int(homing_offsets[motor]),
                range_min=int(range_mins[motor]),
                range_max=int(range_maxes[motor]),
            )

        self.bus.write_calibration(self.calibration)
        self._save_calibration()
        print("Calibration saved to", self.calibration_fpath)

    def configure(self) -> None:
        with self.bus.torque_disabled():
            self.bus.configure_motors()
            for motor in self.bus.motors:
                self.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)
                self.bus.write("P_Coefficient", motor, self.config.position_p_coefficient)
                self.bus.write("I_Coefficient", motor, self.config.position_i_coefficient)
                self.bus.write("D_Coefficient", motor, self.config.position_d_coefficient)

                if motor == "gripper":
                    self.bus.write("Max_Torque_Limit", motor, 500)  # 50% of max torque to avoid burnout
                    self.bus.write("Protection_Current", motor, 250)  # 50% of max current to avoid burnout
                    self.bus.write("Overload_Torque", motor, 25)  # 25% torque when overloaded

    def setup_motors(self) -> None:
        for motor in reversed(self.bus.motors):
            input(f"Connect the controller board to the '{motor}' motor only and press enter.")
            self.bus.setup_motor(motor)
            print(f"'{motor}' motor id set to {self.bus.motors[motor].id}")

    @check_if_not_connected
    def get_observation(self) -> RobotObservation:
        # Read arm position
        start = time.perf_counter()
        with self._seam_lock:
            obs_dict = self.bus.sync_read("Present_Position", num_retry=self.config.num_read_retries)
            obs_dict = {f"{motor}.pos": val for motor, val in obs_dict.items()}
            if self.seam:
                obs_dict["wrist_roll.pos"] = self.seam.to_value(self._seam_ticks())
        dt_ms = (time.perf_counter() - start) * 1e3
        logger.debug(f"{self} read state: {dt_ms:.1f}ms")

        # Capture images from cameras
        for cam_key, cam in self.cameras.items():
            if getattr(cam, "use_rgb", True):
                start = time.perf_counter()
                obs_dict[cam_key] = cam.read_latest()
                dt_ms = (time.perf_counter() - start) * 1e3
                logger.debug(f"{self} read {cam_key}: {dt_ms:.1f}ms")

            if isinstance(cam, DepthCamera) and cam.use_depth:
                start = time.perf_counter()
                obs_dict[f"{cam_key}_depth"] = cam.read_latest_depth()
                dt_ms = (time.perf_counter() - start) * 1e3
                logger.debug(f"{self} read {cam_key} depth: {dt_ms:.1f}ms")

        return obs_dict

    @check_if_not_connected
    def send_action(self, action: RobotAction) -> RobotAction:
        """Command arm to move to a target joint configuration.

        The relative action magnitude may be clipped depending on the configuration parameter
        `max_relative_target`. In this case, the action sent differs from original action.
        Thus, this function always returns the action actually sent.

        Raises:
            RobotDeviceNotConnectedError: if robot is not connected.

        Returns:
            RobotAction: the action sent to the motors, potentially clipped.
        """

        goal_pos = {key.removesuffix(".pos"): val for key, val in action.items() if key.endswith(".pos")}
        # wrist_roll in speed mode is driven by _seam_drive, not by Goal_Position
        seam_goal = goal_pos.pop("wrist_roll", None) if self.seam else None

        with self._seam_lock:
            # Cap goal position when too far away from present position.
            # /!\ Slower fps expected due to reading from the follower.
            if self.config.max_relative_target is not None:
                present_pos = self.bus.sync_read("Present_Position", num_retry=self.config.num_read_retries)
                goal_present_pos = {key: (g_pos, present_pos[key]) for key, g_pos in goal_pos.items()}
                goal_pos = ensure_safe_goal_position(goal_present_pos, self.config.max_relative_target)

            # Send goal position to the arm
            self.bus.sync_write("Goal_Position", goal_pos)
            sent = dict(goal_pos)
            if seam_goal is not None:
                sent["wrist_roll"] = self._seam_drive(seam_goal)
        return {f"{motor}.pos": sent[motor] for motor in self.bus.motors if motor in sent}

    def _seam_read(self, data_name: str) -> int:
        """Read wrist_roll. sync_read checks only that the reply arrived, like mirror_leader's read_pos:
        a status flag the motor reports (e.g. overload) does not stop the loop."""
        return self.bus.sync_read(
            data_name, "wrist_roll", normalize=False, num_retry=self.config.num_read_retries
        )["wrist_roll"]

    def _seam_write(self, data_name: str, value: int) -> None:
        """Write to wrist_roll. Like mirror_leader, a status flag in the reply does not stop the loop."""
        try:
            self.bus.write(data_name, "wrist_roll", value, normalize=False)
        except RuntimeError as e:  # the write arrived; the motor only reported a status flag
            flag = str(e).split("[RxPacketError]")[-1].strip()
            if flag != self._seam_flag:  # show each new flag once, not 60 times a second
                self._seam_flag = flag
                logger.warning(f"{self}: wrist_roll reports {flag}")

    def _seam_set_mode(self, mode: int) -> None:
        """Change wrist_roll's operating mode. The motor restarts after this EEPROM write (as in mirror_leader)."""
        self._seam_write("Torque_Enable", 0)
        self._seam_write("Lock", 0)
        self._seam_write("Operating_Mode", mode)
        self._seam_write("Lock", 1)
        time.sleep(1.0)
        self._seam_wait_ready()

    def _seam_wait_ready(self) -> None:
        """Wait (up to 3 s) until wrist_roll answers a ping. It restarts after a mode change, and on a low
        5 V supply a voltage dip (e.g. all joints switching torque on at once) can restart it too."""
        for _ in range(30):
            try:
                if self.bus.ping("wrist_roll") is not None:
                    break
            except IndexError:  # truncated reply while the motor is still booting
                self.bus.port_handler.is_using = False
            time.sleep(0.1)
        self.bus.port_handler.clearPort()

    def _seam_stop_leftover(self) -> None:
        """A run that was killed can leave wrist_roll in speed mode, still turning: stop it first."""
        if self._seam_read("Operating_Mode") != OperatingMode.POSITION.value:
            self._seam_write("Goal_Velocity", 0)
            self._seam_set_mode(OperatingMode.POSITION.value)
            logger.warning("wrist_roll was left in speed mode: stopped and put back in position mode")

    def _seam_start(self) -> None:
        """Put wrist_roll in speed mode, holding still (as mirror_leader.start_velocity)."""
        self._seam_wait_ready()  # configure() just switched torque on for every joint
        self._seam_homing = self._seam_read("Homing_Offset")
        self._seam_write("Goal_Velocity", 0)
        self._seam_set_mode(OperatingMode.VELOCITY.value)
        self._seam_write("Goal_Velocity", 0)
        self._seam_write("Acceleration", self.config.wrist_roll_acceleration)
        self._seam_write("Torque_Enable", 1)
        atexit.register(self._seam_emergency_stop)
        self._seam_watch_end.clear()
        self._seam_watchdog = threading.Thread(
            target=self._seam_watch, name="wrist_roll watchdog", daemon=True
        )
        self._seam_watchdog.start()
        logger.info(f"{self}: wrist_roll in speed mode (homing {self._seam_homing}), moves along its range")

    def _seam_ticks(self) -> int:
        """wrist_roll in the homed frame. In speed mode Present_Position ignores the homing offset."""
        return (self._seam_read("Present_Position") - self._seam_homing) % TURN

    def _seam_drive(self, value: float) -> float:
        """One step of mirror_leader's speed loop towards `value` (-100..100 along the range)."""
        assert self.seam is not None  # only called when wrist_roll_range_file is set
        goal = self.seam.value_to_offset(value)
        current = self.seam.offset(self._seam_ticks())
        speed = velocity_command(
            goal,
            current,
            self.seam.span,
            self.config.wrist_roll_kp,
            self.config.wrist_roll_max_speed,
            self.config.wrist_roll_deadband,
        )
        self._seam_write("Goal_Velocity", speed)
        self._seam_last_drive = time.monotonic()
        self._seam_moving = speed != 0
        return goal / self.seam.span * 200 - 100

    def _seam_watch(self) -> None:
        """Watchdog thread: stop wrist_roll when no command came for wrist_roll_stop_after_s.

        In speed mode the motor keeps its last speed. lerobot-record sends no command while it saves an
        episode or finishes the dataset, so without this the wrist could keep turning during those pauses.
        """
        while not self._seam_watch_end.wait(0.05):
            with self._seam_lock:
                idle = time.monotonic() - self._seam_last_drive
                if not self._seam_moving or idle < self.config.wrist_roll_stop_after_s:
                    continue
                self._seam_moving = False  # one try: a bus that fails here fails in the control loop too
                try:
                    self._seam_write("Goal_Velocity", 0)
                except Exception as e:  # the control loop reports bus errors itself; keep watching
                    logger.warning(f"{self}: wrist_roll watchdog could not stop it: {e}")
                    continue
                logger.info(f"{self}: wrist_roll stopped, no command for {idle:.1f} s")

    def _seam_stop(self) -> None:
        """Back to position mode, holding where it is (order from mirror_leader.stop_velocity)."""
        # Ctrl+C can land in the middle of a bus transfer and leave the port marked busy, so the stop
        # below would fail and leave the wrist in speed mode (P-006): free the port first, as _seam_set_mode does
        self.bus.port_handler.is_using = False
        self.bus.port_handler.clearPort()
        self._seam_write("Goal_Velocity", 0)
        ticks = self._seam_ticks()
        self._seam_set_mode(OperatingMode.POSITION.value)
        # writing Goal_Position turns torque on: write the goal first; disconnect() turns torque off after
        self._seam_write("Goal_Position", ticks)
        logger.info(f"{self}: wrist_roll back in position mode at {ticks}")

    def _seam_emergency_stop(self) -> None:
        """Last resort when the program ends without disconnect(): stop wrist_roll from turning."""
        if self.bus.is_connected:
            with contextlib.suppress(Exception):
                self._seam_write("Goal_Velocity", 0)

    @check_if_not_connected
    def disconnect(self):
        if self.seam:
            self._seam_watch_end.set()  # end the watchdog first: _seam_stop uses the bus alone
            if self._seam_watchdog is not None:
                self._seam_watchdog.join()
                self._seam_watchdog = None
            self._seam_stop()
        self.bus.disconnect(self.config.disable_torque_on_disconnect)
        for cam in self.cameras.values():
            cam.disconnect()

        logger.info(f"{self} disconnected.")


SO100Follower = SOFollower
SO101Follower = SOFollower
