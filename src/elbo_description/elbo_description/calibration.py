"""Pure calibration math and file checks for Elbo (no serial access here).

Each motor is measured at both physical stops with its homing offset set to 0,
so the recorded positions are raw encoder ticks. Positions are unwrapped while
the joint moves, so a travel that crosses the 4095 -> 0 boundary stays valid.

From the two stops this module derives:

* a homing offset that puts the middle of the measured travel at tick 2048,
  so the whole travel stays inside 0..4095 after the offset is written;
* ``direction``: +1 when increasing ticks mean a positive URDF angle;
* ``center_tick``: the tick that the hardware plugin reports as 0 rad;
* ROS joint limits and EEPROM position limits, both inside the stops.

Arm-joint zero comes from one of two methods:

* ``stops`` (default): the measured travel is centred on ``STOP_ANGLES``, the
  angles where the CAD parts meet their stops.
* ``pose``: the joint is held at its URDF zero pose during calibration.

Limits never leave ``CANONICAL_LIMITS``, even if a joint can be pushed further by
hand: the parts collide just beyond them.

The gripper is anchored at its closed stop, like the so_arm101_pgripper
workspace: 0 rad is open and positive angles close the jaws.
"""

from __future__ import annotations

import copy
import math
import os
import tempfile
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

import yaml


MOTOR_IDS = {
    "joint_1": 1,
    "joint_2": 2,
    "joint_3": 3,
    "joint_4": 4,
    "joint_5": 5,
    "joint_6": 6,
    "gripper": 7,
}
ARM_JOINTS = tuple(name for name in MOTOR_IDS if name != "gripper")
TICKS_PER_TURN = 4096
CENTER_TICK = 2048
MAX_HOMING_OFFSET = 2047
RAD_PER_TICK = 2 * math.pi / TICKS_PER_TURN
CANONICAL_LIMITS = {
    "joint_1": (-1.5509, 1.5509),
    "joint_2": (-1.5707, 1.6122),
    "joint_3": (-1.7533, 1.6057),
    "joint_4": (-2.62, 3.252),
    "joint_5": (-1.3775, 1.7641),
    "joint_6": (-3.2014, 2.7336),
    "gripper": (0.0, 2.2028),
}
# Where the arm joints stop. For joint_2 and joint_3 these are the angles where the
# CAD meshes touch; the other joints use the original design's limits.
STOP_ANGLES = {
    **{name: CANONICAL_LIMITS[name] for name in ARM_JOINTS},
    "joint_2": (-1.575, 1.623),
    "joint_3": (-1.728, 1.649),
}
# Distance kept from each arm stop, about 3 degrees.
DEFAULT_MARGIN_TICKS = 34
# The gripper may be commanded this far past its open and closed ends.
GRIPPER_TOLERANCE_TICKS = 8
# Minimum travel that counts as a real sweep, about 9 degrees.
MIN_SPAN_TICKS = 100
# Warn when the measured travel differs this much from the CAD travel.
SPAN_WARNING_RAD = math.radians(15)
# Runtime servo settings written by the hardware plugin on every start.
# P/I/D follow norma-core's ELROBOT_PID preset (st3215 driver presets.rs).
PID = {"p_coefficient": 16, "i_coefficient": 0, "d_coefficient": 0}
GRIPPER_PROTECTION = {"max_torque_limit": 500, "protection_current": 250, "overload_torque": 25}


class CalibrationError(ValueError):
    """Raised when a measurement cannot produce a safe calibration."""


@dataclass(frozen=True)
class Measurement:
    """Unwrapped raw ticks (homing offset 0) for one motor."""

    positive_stop: int
    negative_stop: int
    zero: int | None = None


def unwrap(previous_unwrapped: int, raw_tick: int) -> int:
    """Continue an unwrapped tick count with a new raw 0..4095 reading."""
    if not 0 <= raw_tick < TICKS_PER_TURN:
        raise CalibrationError(f"raw tick {raw_tick} is outside 0..4095")
    delta = raw_tick - previous_unwrapped % TICKS_PER_TURN
    if delta > TICKS_PER_TURN // 2:
        delta -= TICKS_PER_TURN
    elif delta < -TICKS_PER_TURN // 2:
        delta += TICKS_PER_TURN
    return previous_unwrapped + delta


def homing_offset_for(actual_tick: int) -> int:
    """Homing offset that makes ``actual_tick`` read close to tick 2048.

    Feetech reports Present_Position = actual - Homing_Offset (mod 4096), and the
    offset register holds -2047..2047 in sign-magnitude form.
    """
    offset = (actual_tick - CENTER_TICK) % TICKS_PER_TURN
    if offset > TICKS_PER_TURN // 2:
        offset -= TICKS_PER_TURN
    return max(-MAX_HOMING_OFFSET, min(MAX_HOMING_OFFSET, offset))


def _present_ticks(measurement: Measurement) -> tuple[int, int, int, int | None, int]:
    """Return homing offset and present ticks of both stops (and the zero pose)."""
    positive, negative = measurement.positive_stop, measurement.negative_stop
    span = abs(positive - negative)
    if span < MIN_SPAN_TICKS:
        raise CalibrationError(
            f"the joint moved only {span} ticks between the stops; move it to both physical stops"
        )
    if span >= TICKS_PER_TURN - 2 * GRIPPER_TOLERANCE_TICKS:
        raise CalibrationError(f"measured travel of {span} ticks is a full turn or more")
    middle = (positive + negative) // 2
    homing = homing_offset_for(middle % TICKS_PER_TURN)
    middle_present = (middle % TICKS_PER_TURN - homing) % TICKS_PER_TURN
    positive_present = middle_present + positive - middle
    negative_present = middle_present + negative - middle
    zero_present = None if measurement.zero is None else middle_present + measurement.zero - middle
    for tick in (positive_present, negative_present):
        if not 0 <= tick < TICKS_PER_TURN:
            raise CalibrationError("measured travel does not fit in one encoder turn")
    return homing, positive_present, negative_present, zero_present, middle_present


def calibrate_arm_joint(
    name: str, measurement: Measurement, margin_ticks: int = DEFAULT_MARGIN_TICKS
) -> dict:
    """Derive the motor and ROS calibration of one arm joint from its two stops."""
    if name not in ARM_JOINTS:
        raise CalibrationError(f"{name} is not an arm joint")
    homing, positive, negative, zero, middle = _present_ticks(measurement)
    direction = 1 if positive > negative else -1
    canonical_lower, canonical_upper = CANONICAL_LIMITS[name]
    stop_lower, stop_upper = STOP_ANGLES[name]
    warnings = []

    if zero is None:
        stop_center = round((stop_lower + stop_upper) / 2 / RAD_PER_TICK)
        center_tick = middle - direction * stop_center
    else:
        if not min(positive, negative) < zero < max(positive, negative):
            raise CalibrationError("the zero pose is not between the two stops")
        center_tick = zero
    if not 0 <= center_tick < TICKS_PER_TURN:
        raise CalibrationError(f"center tick {center_tick} is outside 0..4095")

    def angle(tick: int) -> float:
        return direction * (tick - center_tick) * RAD_PER_TICK

    lower = max(angle(negative) + margin_ticks * RAD_PER_TICK, canonical_lower)
    upper = min(angle(positive) - margin_ticks * RAD_PER_TICK, canonical_upper)
    if not lower < 0.0 < upper:
        raise CalibrationError(
            f"zero is not inside the safe range {lower:.3f}..{upper:.3f} rad; "
            "use a smaller margin or re-measure the stops"
        )

    measured_span = abs(positive - negative) * RAD_PER_TICK
    stop_span = stop_upper - stop_lower
    if abs(measured_span - stop_span) > SPAN_WARNING_RAD:
        warnings.append(
            f"measured travel {math.degrees(measured_span):.0f} deg differs from the CAD travel "
            f"{math.degrees(stop_span):.0f} deg; check that the joint reached both stops"
        )
    if zero is not None:
        for label, measured, expected in (
            ("negative", angle(negative), stop_lower),
            ("positive", angle(positive), stop_upper),
        ):
            if abs(measured - expected) > SPAN_WARNING_RAD:
                warnings.append(
                    f"{label} stop is at {measured:.2f} rad but the CAD model expects {expected:.2f} rad"
                )

    # Round inward, so the motor's own range never passes a limit. The small term
    # absorbs floating-point noise when a limit falls exactly on a tick.
    low_tick, high_tick = sorted(center_tick + direction * limit / RAD_PER_TICK for limit in (lower, upper))
    return {
        "id": MOTOR_IDS[name],
        "drive_mode": 0,
        "homing_offset": homing,
        "range_min": math.ceil(low_tick - 1e-6),
        "range_max": math.floor(high_tick + 1e-6),
        "center_tick": center_tick,
        "direction": direction,
        "lower": lower,
        "upper": upper,
        "zero_method": "stops" if zero is None else "pose",
        "warnings": warnings,
    }


def calibrate_gripper(measurement: Measurement) -> dict:
    """Derive the gripper calibration. The positive stop is the closed stop."""
    homing, closed, opened, _, _ = _present_ticks(measurement)
    direction = 1 if closed > opened else -1
    span = abs(closed - opened)
    canonical_ticks = int(CANONICAL_LIMITS["gripper"][1] / RAD_PER_TICK)
    travel = min(span, canonical_ticks)
    warnings = []
    if span < canonical_ticks:
        warnings.append(
            f"gripper travel {span * RAD_PER_TICK:.3f} rad is shorter than the CAD travel "
            f"{CANONICAL_LIMITS['gripper'][1]} rad; lower the SRDF 'close' state to the new upper limit"
        )

    center_tick = closed - direction * travel
    tolerance = GRIPPER_TOLERANCE_TICKS
    ends = (center_tick - direction * tolerance, closed + direction * tolerance)
    range_min = max(0, min(ends))
    range_max = min(TICKS_PER_TURN - 1, max(ends))
    return {
        "id": MOTOR_IDS["gripper"],
        "drive_mode": 0,
        "homing_offset": homing,
        "range_min": range_min,
        "range_max": range_max,
        "center_tick": center_tick,
        "direction": direction,
        "lower": -tolerance * RAD_PER_TICK,
        "upper": (travel + tolerance) * RAD_PER_TICK,
        "zero_method": "closed_stop",
        "warnings": warnings,
    }


def calibrate(name: str, measurement: Measurement, margin_ticks: int = DEFAULT_MARGIN_TICKS) -> dict:
    if name == "gripper":
        return calibrate_gripper(measurement)
    return calibrate_arm_joint(name, measurement, margin_ticks)


def check_bus_ids(found: Iterable[int]) -> None:
    """Refuse an arm that does not have exactly Elbo's motors."""
    found, expected = set(found), set(MOTOR_IDS.values())
    if extra := sorted(found - expected):
        raise CalibrationError(
            f"motor ID {', '.join(map(str, extra))} answered, but Elbo only has IDs 1 to {max(expected)}. "
            "Is another arm connected to this port?"
        )
    if missing := sorted(expected - found):
        raise CalibrationError(f"missing motor IDs: {', '.join(map(str, missing))}")


# Alarm bits of the STS3215 Status register (address 65). The names are those Feetech's SDK
# (feetech-servo-sdk 1.0.0, scservo_sdk/protocol_packet_handler.py, ERRBIT_*) gives the same
# bits of a status packet's error byte; other bits are reported by number.
STATUS_BITS = {0: "input voltage", 1: "angle sensor", 2: "overheat", 3: "overcurrent", 5: "overload"}


def describe_status(status: int) -> str:
    """Name the alarm bits set in a Status value, for example 'input voltage, overload'."""
    return ", ".join(STATUS_BITS.get(bit, f"bit {bit}") for bit in range(8) if status >> bit & 1)


def check_status(statuses: dict[str, int], context: str = "nothing written") -> None:
    """Refuse to write while any motor reports an alarm."""
    alarms = [
        f"{name} (servo ID {MOTOR_IDS[name]}): status 0x{status:02x} ({describe_status(status)})"
        for name, status in statuses.items()
        if status
    ]
    if alarms:
        raise CalibrationError(
            f"motor alarm, {context}: " + "; ".join(alarms) + ". Check the supply voltage and the wiring, "
            "let hot motors cool down, and run `--check` until every status is 0; if a bit stays set, "
            "switch the arm's power off and on."
        )


def parse_ping_replies(data: bytes) -> dict[int, int]:
    """IDs and status bytes of the answers to a broadcast ping (6-byte Feetech status packets).

    Anything that is not a clean sequence of such packets is refused: two servos with one
    ID, or a device that is not a Feetech servo, garble the answers.
    """
    found: dict[int, int] = {}
    index = 0
    while index < len(data):
        packet = data[index : index + 6]
        if len(packet) < 6 or packet[:2] != b"\xff\xff" or packet[3] != 2 or packet[5] != (~sum(packet[2:5]) & 0xFF):
            raise CalibrationError(
                f"garbled answer to the broadcast ping at byte {index}: {data[index:index + 12].hex(' ')}. "
                "Two motors may share an ID, or another device is on the bus."
            )
        motor_id, status = packet[2], packet[4]
        if motor_id in found:
            raise CalibrationError(f"motor ID {motor_id} answered twice: two motors may share that ID")
        found[motor_id] = status
        index += 6
    return found


def _load_section(path: str, section: str) -> dict:
    try:
        data = yaml.safe_load(Path(path).read_text())
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as error:
        raise CalibrationError(f"cannot read {path}: {error}") from error
    entries = data.get(section) if isinstance(data, dict) else None
    if not isinstance(entries, dict) or not all(isinstance(item, dict) for item in entries.values()):
        raise CalibrationError(f"{path} has no valid '{section}' section")
    if set(entries) != set(MOTOR_IDS):
        raise CalibrationError(f"{path} must contain exactly: {', '.join(MOTOR_IDS)}")
    return entries


def check_hardware_files(joint_config: str, limits: str) -> None:
    """Refuse calibration files that belong to another arm or allow a collision."""
    for name, item in _load_section(joint_config, "joints").items():
        if item.get("id") != MOTOR_IDS[name]:
            raise CalibrationError(f"{joint_config}: {name} must use motor ID {MOTOR_IDS[name]}")
    for name, item in _load_section(limits, "joint_limits").items():
        lower, upper = item.get("lower"), item.get("upper")
        low, high = CANONICAL_LIMITS[name]
        slack = 1e-9 + (GRIPPER_TOLERANCE_TICKS * RAD_PER_TICK if name == "gripper" else 0.0)
        if not all(isinstance(value, (int, float)) for value in (lower, upper)):
            raise CalibrationError(f"{limits}: {name} needs a lower and an upper limit")
        if not low - slack <= lower < upper <= high + slack:
            raise CalibrationError(f"{limits}: {name} {lower}..{upper} rad is outside {low}..{high} rad")


def validate_record(record: dict) -> None:
    """Check a complete calibration record before files are generated."""
    if set(record) != set(MOTOR_IDS):
        raise CalibrationError(f"calibration must contain exactly: {', '.join(MOTOR_IDS)}")
    for name, item in record.items():
        if item.get("id") != MOTOR_IDS[name]:
            raise CalibrationError(f"{name} must use servo id {MOTOR_IDS[name]}")
        if not 0 <= item["range_min"] < item["range_max"] <= TICKS_PER_TURN - 1:
            raise CalibrationError(f"{name} has an invalid EEPROM tick range")
        if abs(item["homing_offset"]) > MAX_HOMING_OFFSET:
            raise CalibrationError(f"{name} homing offset is out of range")
        if item["direction"] not in (-1, 1) or not 0 <= item["center_tick"] < TICKS_PER_TURN:
            raise CalibrationError(f"{name} has an invalid coordinate mapping")
        if not item["lower"] < item["upper"]:
            raise CalibrationError(f"{name} has invalid joint limits")


def merge_record(existing: dict | None, updates: dict) -> dict:
    """Replace the measured joints in an existing record."""
    result = copy.deepcopy(existing or {})
    result.update(copy.deepcopy(updates))
    return result


def atomic_write(path: Path, text: str) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as tmp:
        tmp.write(text)
        tmp_path = Path(tmp.name)
    os.replace(tmp_path, path)


def archive_existing(path: Path, stamp: str) -> Path | None:
    path = Path(path)
    if not path.exists():
        return None
    backup = path.with_name(f"{path.stem}.{stamp}.previous{path.suffix}")
    if backup.exists():
        raise FileExistsError(backup)
    path.replace(backup)
    return backup


def _joint_yaml(record: dict, *, include_eeprom: bool) -> str:
    lines = ["joints:"]
    for name in MOTOR_IDS:
        item = record[name]
        lines.extend(
            [
                f"  {name}:",
                f"    id: {item['id']}",
                f"    center_tick: {item['center_tick']}",
                f"    direction: {item['direction']}",
            ]
        )
        if include_eeprom:
            lines.extend(
                [
                    f"    homing_offset: {item['homing_offset']}",
                    f"    range_min: {item['range_min']}",
                    f"    range_max: {item['range_max']}",
                ]
            )
            lines.extend(f"    {key}: {value}" for key, value in PID.items())
            if name == "gripper":
                lines.extend(f"    {key}: {value}" for key, value in GRIPPER_PROTECTION.items())
    return "\n".join(lines) + "\n"


def write_ros_files(directory: Path, robot_id: str, record: dict) -> tuple[Path, Path, Path]:
    """Write the read-only mapping, the motion configuration, and URDF limits."""
    validate_record(record)
    directory = Path(directory)
    state_path = directory / f"{robot_id}.state.yaml"
    control_path = directory / f"{robot_id}.control.yaml"
    limits_path = directory / f"{robot_id}.joint_limits.yaml"

    atomic_write(state_path, _joint_yaml(record, include_eeprom=False))
    atomic_write(control_path, _joint_yaml(record, include_eeprom=True))
    limit_lines = ["joint_limits:"]
    for name in MOTOR_IDS:
        limit_lines.extend(
            [
                f"  {name}:",
                f"    lower: {record[name]['lower']:.12g}",
                f"    upper: {record[name]['upper']:.12g}",
            ]
        )
    atomic_write(limits_path, "\n".join(limit_lines) + "\n")
    return state_path, control_path, limits_path
