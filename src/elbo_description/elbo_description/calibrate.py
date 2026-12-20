"""Interactive Elbo calibration over the Feetech bus.

LeRobot has no Elbo robot class, so this script drives LeRobot's generic
SerialMotorsBus directly. First it checks that exactly servo IDs 1 to 7 answer on
the port, and touches nothing otherwise. Then, for every selected motor, it:

1. resets the homing offset to 0 and opens the EEPROM position limits;
2. samples the position while you move the joint by hand to its positive stop,
   then to its negative stop (and, with --zero-method pose, to its zero pose);
3. computes the homing offset, direction, zero tick, and safe limits;
4. writes Homing_Offset and Min/Max_Position_Limit to EEPROM and reads them back.

Torque stays disabled for the whole run. If anything fails before the final
write, the previous EEPROM calibration is restored.

With --check it writes nothing: it compares the calibration stored in the servos
with the record file, prints the present positions, and leaves torque as it was.
"""

from __future__ import annotations

import argparse
import json
import select
import sys
import time
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

from elbo_description.calibration import (
    DEFAULT_MARGIN_TICKS,
    MOTOR_IDS,
    RAD_PER_TICK,
    CalibrationError,
    Measurement,
    archive_existing,
    atomic_write,
    calibrate,
    check_bus_ids,
    merge_record,
    unwrap,
    validate_record,
    write_ros_files,
)

SCHEMA = "elbo-calibration/1"
MODEL = "sts3215"
CALIBRATION_FIELDS = ("id", "drive_mode", "homing_offset", "range_min", "range_max")

# Positive directions in the zero pose: upper arm vertical, forearm and gripper
# horizontal and pointing forward (+X of base_link), camera on top.
POSITIVE_HINTS = {
    "joint_1": "base turns counterclockwise seen from above (gripper swings to the robot's left)",
    "joint_2": "upper arm tilts forward, toward the gripper side",
    "joint_3": "forearm pitches down, toward the table",
    "joint_4": "forearm rolls counterclockwise, seen from behind the robot looking toward the gripper",
    "joint_5": "gripper pitches down, toward the table",
    "joint_6": "gripper rolls counterclockwise, seen from behind the robot looking toward the jaws",
    "gripper": "jaws CLOSE",
}
NEGATIVE_HINTS = {name: "the opposite direction" for name in POSITIVE_HINTS}
NEGATIVE_HINTS["gripper"] = "jaws OPEN fully"


def _wait_enter_while_sampling(read_tick, start_unwrapped: int, label: str) -> int:
    """Track the unwrapped position until ENTER is pressed; return the final value."""
    unwrapped = start_unwrapped
    last_print = 0.0
    while True:
        try:
            unwrapped = unwrap(unwrapped, read_tick())
        except (ConnectionError, RuntimeError) as error:
            print(f"\n  read retry: {error}")
        now = time.monotonic()
        if now - last_print > 0.1:
            print(f"\r  {label}: raw {unwrapped % 4096:4d}  unwrapped {unwrapped:6d}   ", end="", flush=True)
            last_print = now
        if select.select([sys.stdin], [], [], 0.02)[0]:
            sys.stdin.readline()
            print()
            return unwrapped


def _measure(bus, name: str, zero_method: str) -> Measurement:
    def read_tick() -> int:
        # Below tick 0 the servo counts on into negative numbers instead of wrapping to 4095.
        return int(bus.read("Present_Position", name, normalize=False, num_retry=3)) % 4096

    print(f"\n=== {name} (servo ID {MOTOR_IDS[name]}) ===")
    print("Move only this joint. Keep the others still and support the arm.")
    start = read_tick()
    print(f"Positive direction: {POSITIVE_HINTS[name]}.")
    print("Move it slowly and gently to its POSITIVE physical stop, then press ENTER.")
    positive = _wait_enter_while_sampling(read_tick, start, name)
    print(f"Now move it through the whole travel to the NEGATIVE stop ({NEGATIVE_HINTS[name]}), then press ENTER.")
    negative = _wait_enter_while_sampling(read_tick, positive, name)
    zero = None
    if zero_method == "pose" and name != "gripper":
        print("Hold the joint at its zero pose (see README), then press ENTER.")
        zero = _wait_enter_while_sampling(read_tick, negative, name)
    return Measurement(positive_stop=positive, negative_stop=negative, zero=zero)


def _print_result(name: str, item: dict) -> None:
    print(
        f"  direction {item['direction']:+d}, homing offset {item['homing_offset']}, "
        f"zero tick {item['center_tick']}, EEPROM {item['range_min']}..{item['range_max']}, "
        f"ROS {item['lower']:.3f}..{item['upper']:.3f} rad ({item['zero_method']})"
    )
    for warning in item["warnings"]:
        print(f"  WARNING: {warning}")


def scan_bus_ids(port: str, num_retry: int = 3) -> dict[int, int]:
    """Every servo ID answering a broadcast ping on ``port``, with its model number.

    LeRobot's bus has no broadcast ping of its own, so rustypot, its serial layer,
    sends one at LeRobot's baud rate and reads the model number of each servo that
    answered. Only reads: nothing is written to any servo.
    """
    import rustypot
    from lerobot.motors import SerialMotorsBus

    _, definition = rustypot.find_model(MODEL)
    timeout = SerialMotorsBus.default_timeout / 1000
    found: dict[int, int] = {}
    for _ in range(1 + num_retry):  # an empty answer is tried again, as 0.6.1's broadcast_ping(num_retry=3) did
        with rustypot.Bus(port, SerialMotorsBus.default_baudrate, timeout, {}) as raw:
            found = raw.broadcast_scan(definition)
        if found:
            break
    return found


def connect_elbo(port: str):
    """Connect to Elbo's seven servos after checking that no other servo is on the bus.

    The ID check and LeRobot's handshake (model number and firmware of each motor) only
    read. If either fails, the port is closed with the torque left as it was.
    """
    from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus

    check_bus_ids(scan_bus_ids(port))
    motors = {name: Motor(motor_id, MODEL, MotorNormMode.RANGE_M100_100) for name, motor_id in MOTOR_IDS.items()}
    bus = SerialMotorsBus(port=port, motors=motors)
    try:
        bus.connect()
    except Exception:
        bus.disconnect(disable_torque=False)  # leave an unknown arm exactly as it was
        raise
    return bus


def _calibration_fields(calibration) -> dict:
    return {key: int(getattr(calibration, key)) for key in CALIBRATION_FIELDS}


def check(port: str, json_path: Path) -> int:
    """Compare the servos' stored calibration with the record; write nothing."""
    if not json_path.is_file():
        raise FileNotFoundError(f"--check needs a calibration record: {json_path}")
    record = json.loads(json_path.read_text())["motors"]
    validate_record(record)

    bus = connect_elbo(port)
    try:
        stored = bus.read_calibration()
        present = {name: int(bus.read("Present_Position", name, normalize=False, num_retry=3)) for name in MOTOR_IDS}
    finally:
        bus.disconnect(disable_torque=False)  # torque stays as it was

    matches = True
    print(f"Stored servo calibration compared with {json_path}:")
    for name, motor_id in MOTOR_IDS.items():
        item = record[name]
        actual = _calibration_fields(stored[name])
        differences = [f"{key} servo {actual[key]} record {item[key]}" for key in CALIBRATION_FIELDS if actual[key] != item[key]]
        tick = present[name] % 4096
        angle = item["direction"] * (tick - item["center_tick"]) * RAD_PER_TICK
        position = f"present tick {tick:4d} ({angle:+.3f} rad)"
        if differences:
            matches = False
            print(f"  {name} (servo ID {motor_id}): MISMATCH {'; '.join(differences)}; {position}")
        else:
            print(
                f"  {name} (servo ID {motor_id}): OK homing offset {actual['homing_offset']}, "
                f"EEPROM {actual['range_min']}..{actual['range_max']}; {position}"
            )
    print("The servos hold the record." if matches else "The servos do NOT hold the record.")
    return 0 if matches else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="Validated serial port, for example /dev/ttyACM0")
    parser.add_argument("--robot-id", required=True, help="Stable calibration ID, for example elbo")
    parser.add_argument("--calibration-dir", type=Path, default=Path("config/hardware"))
    parser.add_argument(
        "--joint",
        action="append",
        choices=list(MOTOR_IDS),
        help="Calibrate only this motor (repeatable). Needs an existing full calibration.",
    )
    parser.add_argument(
        "--zero-method",
        choices=["stops", "pose"],
        default="stops",
        help="stops: centre the measured travel on the CAD travel; pose: hold each joint at its zero pose",
    )
    parser.add_argument("--margin-ticks", type=int, default=DEFAULT_MARGIN_TICKS)
    parser.add_argument(
        "--check",
        action="store_true",
        help="Write nothing: compare the servos' stored calibration with the record, exit 0 if they match",
    )
    args = parser.parse_args()
    if args.check and args.joint:
        parser.error("--check compares every motor; leave out --joint")

    directory = args.calibration_dir.resolve()
    json_path = directory / f"{args.robot_id}.json"
    if args.check:
        return check(args.port, json_path)
    selected = args.joint or list(MOTOR_IDS)
    existing = None
    if args.joint:
        if not json_path.is_file():
            raise FileNotFoundError(f"--joint needs an existing full calibration: {json_path}")
        existing = json.loads(json_path.read_text())["motors"]
        validate_record(existing)

    print(f"WARNING: calibration disables torque and rewrites servo EEPROM on {', '.join(selected)}.")
    print("Support the arm: with torque off it falls under its own weight.")
    print("Tip: run `pixi run display` in another terminal and move a slider to see each positive direction.")
    if input("Type WRITE_EEPROM to continue: ").strip() != "WRITE_EEPROM":
        print("Cancelled; no command was sent.")
        return 2

    from lerobot.motors import MotorCalibration

    bus = connect_elbo(args.port)
    updates = {}
    measurements = {}
    previous = {}
    committed = False
    try:
        bus.disable_torque()
        stored = bus.read_calibration()
        previous = {name: stored[name] for name in selected}
        for name in selected:
            bus.write_calibration(
                {name: MotorCalibration(id=MOTOR_IDS[name], drive_mode=0, homing_offset=0, range_min=0, range_max=4095)},
                cache=False,
            )
            while True:
                measurement = _measure(bus, name, args.zero_method)
                try:
                    item = calibrate(name, measurement, args.margin_ticks)
                except CalibrationError as error:
                    print(f"  ERROR: {error}. Repeat this motor.")
                    continue
                _print_result(name, item)
                answer = input("Accept [y], or repeat this motor [r]? ").strip().lower()
                if answer in ("", "y", "yes"):
                    break
            updates[name] = item
            measurements[name] = asdict(measurement)

        record = merge_record(existing, {name: {k: v for k, v in item.items() if k != "warnings"} for name, item in updates.items()})
        validate_record(record)
        print("\nSummary:")
        for name in selected:
            _print_result(name, updates[name])
        if input("Type WRITE_CALIBRATION to store it in EEPROM and config files: ").strip() != "WRITE_CALIBRATION":
            print("Cancelled. Restoring the previous EEPROM calibration.")
            return 2

        new = {
            name: MotorCalibration(
                id=record[name]["id"],
                drive_mode=0,
                homing_offset=record[name]["homing_offset"],
                range_min=record[name]["range_min"],
                range_max=record[name]["range_max"],
            )
            for name in selected
        }
        bus.write_calibration(new, cache=False)
        readback = bus.read_calibration()
        for name, expected in new.items():
            if _calibration_fields(readback[name]) != _calibration_fields(expected):
                raise RuntimeError(f"{name} EEPROM readback differs: {_calibration_fields(readback[name])}")
        committed = True
    finally:
        try:
            if not committed and previous:
                bus.write_calibration(previous, cache=False)
        finally:
            bus.disconnect(disable_torque=True)

    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    directory.mkdir(parents=True, exist_ok=True)
    archive_existing(json_path, stamp)
    atomic_write(json_path, json.dumps({"schema": SCHEMA, "robot_id": args.robot_id, "motors": record}, indent=4) + "\n")
    atomic_write(
        directory / f"{args.robot_id}.{stamp}.stops.json",
        json.dumps({"zero_method": args.zero_method, "raw_unwrapped_ticks": measurements}, indent=4) + "\n",
    )
    state_path, control_path, limits_path = write_ros_files(directory, args.robot_id, record)
    print(f"Calibration record:       {json_path}")
    print(f"ROS state-only mapping:   {state_path}")
    print(f"ROS motion configuration: {control_path}")
    print(f"Calibrated URDF limits:   {limits_path}")
    print("Next: run `pixi run real-rviz` and check every joint direction by hand.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
