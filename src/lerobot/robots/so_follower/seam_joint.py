"""wrist_roll whose range crosses the 4095/0 seam (docs/LOG.md P-004).

Same method as dev_scripts/mirror_leader.py with `--range-files dev_calibration/joint5_maxmin.json
--velocity-ids 5`:
- read: the position is measured along the joint's range, so it never jumps at the seam
- drive (follower only): speed mode with a software position loop along the range, never through the gap

The range file holds MIN and MAX in the homed frame (Present_Position with the homing offset applied).
MIN -> MAX runs towards larger ticks, through 4095/0 when MAX < MIN.
"""

import json
from pathlib import Path

TURN = 4096


def span(lo: int, hi: int) -> int:
    """Ticks from lo to hi going towards larger values (through 4095/0 if hi < lo)."""
    return (hi - lo) % TURN


def unwrap(pos: int, lo: int, rng_span: int) -> float:
    """Distance of pos from lo along the range; positions in the gap split into > span / < 0."""
    d = (pos - lo) % TURN
    gap = TURN - rng_span
    return d - TURN if d > rng_span + gap / 2 else d


def velocity_command(
    goal: float, current: float, rng_span: int, kp: float, max_speed: int, deadband: int
) -> int:
    """Speed towards the goal along the range (same rule as mirror_leader.drive_velocity).

    `goal` and `current` are distances from MIN. At an end of the range the joint only moves back inside.
    """
    err = goal - current
    v = 0.0 if abs(err) <= deadband else kp * err
    if (current <= 0 and v < 0) or (current >= rng_span and v > 0):
        v = 0.0
    return int(max(-max_speed, min(max_speed, v)))


class SeamRange:
    """One arm's range for the joint, from the range file. side: "L" (leader) or "F" (follower)."""

    def __init__(self, range_file: str | Path, side: str):
        rng = json.loads(Path(range_file).read_text(encoding="utf-8-sig"))
        motor_id = int(rng["id"])
        self.lo = int(rng["min"][f"{side}{motor_id}"])
        self.span = span(self.lo, int(rng["max"][f"{side}{motor_id}"]))

    def offset(self, ticks: int) -> float:
        """Homed ticks -> distance from MIN along the range."""
        return unwrap(ticks, self.lo, self.span)

    def to_value(self, ticks: int) -> float:
        """Homed ticks -> -100 (MIN) .. 100 (MAX) along the range."""
        return self.offset(ticks) / self.span * 200 - 100

    def value_to_offset(self, value: float) -> float:
        """-100 .. 100 -> distance from MIN, kept inside the range."""
        return max(0.0, min(float(self.span), (value + 100) / 200 * self.span))
