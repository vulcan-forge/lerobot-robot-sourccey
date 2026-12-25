# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
# Copyright 2025 Vulcan Robotics, Inc. All rights reserved.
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

import json
import logging
from pathlib import Path
from typing import Any, Dict

from lerobot.motors.motors_bus import MotorCalibration

from lerobot_robot_sourccey.motors.homing import set_position_homings
from lerobot_robot_sourccey.motors.gripper import gripper_mode
from lerobot_robot_sourccey.motors.shoulder import shoulder_mode


logger = logging.getLogger(__name__)


class SourcceyLeaderCalibrator:
    """Handles calibration operations for Sourccey leader teleoperators."""

    def __init__(self, teleop):
        self.teleop = teleop
        self.is_right = teleop.config.orientation == "right"
        self.lift_mode = shoulder_mode(teleop.config.orientation, leader=True)

    def default_calibrate(self) -> Dict[str, MotorCalibration]:
        """Perform default calibration."""

        homing_offsets = self._initialize_calibration()

        min_ranges = {}
        max_ranges = {}
        default_calibration = self._load_default_calibration()
        for motor, m in self.teleop.bus.motors.items():
            min_ranges[motor] = default_calibration[motor]["range_min"]
            max_ranges[motor] = default_calibration[motor]["range_max"]

        self.teleop.calibration = self._create_calibration_dict(homing_offsets, min_ranges, max_ranges)
        self.teleop.bus.write_calibration(self.teleop.calibration)
        self._save_calibration()
        logger.info(f"Default calibration completed and saved to {self.teleop.calibration_fpath}")
        return self.teleop.calibration

    def _initialize_calibration(self) -> Dict[str, int]:
        """Initialize the calibration of the robot."""

        shoulder_pan_homing_offset = set_position_homings(
            self.teleop.bus,
            {
                "shoulder_pan": 2568 if self.is_right else 1544,
                "shoulder_lift": 379 if self.is_right else 3636,
                "elbow_flex": 3923 if self.is_right else 112,
                "wrist_flex": 2172 if self.is_right else 2084,
                "wrist_roll": 2074 if self.is_right else 1996,
                "gripper": 5425 if self.is_right else 2714
            }
        )

        # Set the homing offsets for the motors
        homing_offsets = {
            "shoulder_pan": shoulder_pan_homing_offset["shoulder_pan"],
            "shoulder_lift": shoulder_pan_homing_offset["shoulder_lift"],
            "elbow_flex": shoulder_pan_homing_offset["elbow_flex"],
            "wrist_flex": shoulder_pan_homing_offset["wrist_flex"],
            "wrist_roll": shoulder_pan_homing_offset["wrist_roll"],
            "gripper": shoulder_pan_homing_offset["gripper"]
        }

        return homing_offsets

    def _create_calibration_dict(
        self,
        homing_offsets: Dict[str, int],
        range_mins: Dict[str, int],
        range_maxes: Dict[str, int]
    ) -> Dict[str, MotorCalibration]:

        calibration = {}
        for motor, m in self.teleop.bus.motors.items():
            drive_mode = self.lift_mode if motor == "shoulder_lift" else 0
            if motor == "gripper":
                drive_mode = gripper_mode("right" if self.is_right else "left", leader=True)

            range_min = range_mins[motor]
            range_max = range_maxes[motor]

            calibration[motor] = MotorCalibration(
                id=m.id,
                drive_mode=drive_mode,
                homing_offset=homing_offsets[motor],
                range_min=range_min,
                range_max=range_max,
            )
        return calibration

    def _load_default_calibration(self) -> Dict[str, Any]:
        """Use only the packaged ranges. Never synthesize or overwrite missing limits."""
        directory = Path(__file__).parent / "defaults"
        side = "right" if self.is_right else "left"
        with (directory / f"{side}_arm_default_calibration.json").open(encoding="utf-8") as stream:
            return json.load(stream)

    def _save_calibration(self) -> None:
        """Save calibration to file."""
        self.teleop.bus.write_calibration(self.teleop.calibration)
        self.teleop._save_calibration()

