#!/usr/bin/env python

# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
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

from dataclasses import dataclass

from ..config import TeleoperatorConfig


@dataclass
class SOLeaderConfig:
    """Base configuration class for SO Leader teleoperators."""

    # Port to connect to the arm
    port: str

    # Whether to use degrees for angles
    use_degrees: bool = True

    # Number of extra attempts when a `sync_read` of the motors fails. Feetech buses can occasionally
    # return a corrupted status packet ("Incorrect status packet!"), especially when several joints move
    # at once, which otherwise aborts the teleoperation loop. Retries are immediate (no sleep) and only
    # happen on failure, so the steady-state read cost is unchanged.
    num_read_retries: int = 2

    # wrist_roll whose range crosses the 4095/0 seam (docs/LOG.md P-004). Set this to the range file
    # (dev_calibration/joint5_maxmin.json) to read it along its range like dev_scripts/mirror_leader.py:
    # wrist_roll.pos is then -100 (MIN) .. 100 (MAX). Use it together with the follower's setting.
    wrist_roll_range_file: str | None = None

    # gripper whose measured range differs from the calibration file: the leader's gripper moves about
    # 1049..2322 (dev_calibration/joint6_range.json, measured 2026-12-18) while leader_L.json says 1992..3411,
    # so the calibrated value stays near 0 and the follower barely opens. Set this to joint6_range.json to
    # read it along the measured L6 range, as the team app's mirror does: gripper.pos is then 0 (MIN,
    # closed) .. 100 (MAX, open), clamped.
    gripper_range_file: str | None = None


@TeleoperatorConfig.register_subclass("so101_leader")
@TeleoperatorConfig.register_subclass("so100_leader")
@dataclass
class SOLeaderTeleopConfig(TeleoperatorConfig, SOLeaderConfig):
    pass


SO100LeaderConfig = SOLeaderTeleopConfig
SO101LeaderConfig = SOLeaderTeleopConfig
