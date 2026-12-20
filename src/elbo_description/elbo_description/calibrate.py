"""Interactive Elbo calibration over the Feetech bus.

LeRobot has no Elbo robot class, so this script drives LeRobot's generic
SerialMotorsBus directly. First it checks that exactly servo IDs 1 to 7 answer on
the port and that no motor reports an alarm, and touches nothing otherwise. It saves
the calibration the servos hold to ``<robot-id>.<time>.servo-before.json`` before its
first write. Then, for every selected motor, it:

1. resets the homing offset to 0 and opens the EEPROM position limits;
2. samples the position while you move the joint by hand to its positive stop,
   then to its negative stop (and, with --zero-method pose, to its zero pose);
3. computes the homing offset, direction, zero tick, and safe limits;
4. writes Homing_Offset and Min/Max_Position_Limit to EEPROM and reads them back.

Torque stays disabled for the whole run. If anything fails or is cancelled before
the final write is confirmed, Ctrl-C included, the previous calibration is written
back, read back and compared, and the script says which joints, if any, do not hold
it.

With --check it writes nothing: it compares the calibration stored in the servos
with the record file, prints each motor's status and voltage and its present
position, and leaves torque as it was. Exit 0: everything matches and no alarm;
1: a mismatch or an alarm; 3: the arm could not be checked.
"""

from __future__ import annotations

import argparse
import json
import select
import sys
import time
import traceback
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
    check_status,
    describe_status,
    merge_record,
    parse_ping_replies,
    unwrap,
    validate_record,
    write_ros_files,
)

SCHEMA = "elbo-calibration/1"
BEFORE_SCHEMA = "elbo-servo-before/1"
MODEL = "sts3215"
CALIBRATION_FIELDS = ("id", "drive_mode", "homing_offset", "range_min", "range_max")
# The calibration registers, in the order write_calibration writes them, with their record keys.
REGISTERS = (("homing_offset", "Homing_Offset"), ("range_min", "Min_Position_Limit"), ("range_max", "Max_Position_Limit"))
RESET_VALUES = (0, 0, 4095)  # homing offset, range_min, range_max while a joint is measured
CHECK_COULD_NOT = 3
RESTORE_NOT_VERIFIED = 4  # the run ended without a verified restore: run `--check`
# A Feetech protocol-0 PING to the broadcast id: FF FF, id FE, length 2, instruction 1, checksum.
BROADCAST_PING = bytes([0xFF, 0xFF, 0xFE, 0x02, 0x01, 0xFE])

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


def ping_bus_ids(port: str, num_retry: int = 3) -> dict[int, int]:
    """Every servo ID answering a broadcast ping on ``port``, with its status byte.

    LeRobot 0.7 has no broadcast ping, and rustypot's broadcast scan drops an ID whose
    model number cannot be read. So the ping is sent here, as LeRobot 0.6.1's
    broadcast_ping did, and every answer counts. Sends nothing but that PING.
    """
    import serial
    from lerobot.motors import SerialMotorsBus

    baudrate = SerialMotorsBus.default_baudrate
    # As long as LeRobot 0.6.1 listened: 253 answers of 6 bytes at 10 bits a byte, 3 ms
    # per ID, and 16 ms for the latency timer of a USB adapter.
    window = 6 * 253 * 10 / baudrate + 0.003 * 253 + 0.016
    for _ in range(1 + num_retry):  # no answer at all is tried again, as 0.6.1 did
        with serial.Serial(port, baudrate, timeout=0.01) as link:
            link.reset_input_buffer()
            link.write(BROADCAST_PING)
            link.flush()
            answer = bytearray()
            deadline = time.monotonic() + window
            while time.monotonic() < deadline:
                answer += link.read(4096)
        if answer:
            return parse_ping_replies(bytes(answer))
    return {}


def read_health(bus) -> dict[str, tuple[int, int]]:
    """Status (alarm bits) and Present_Voltage (0.1 V) of every motor. Only reads."""
    status = bus.sync_read("Status", normalize=False, num_retry=3)
    voltage = bus.sync_read("Present_Voltage", normalize=False, num_retry=3)
    return {name: (int(status[name]), int(voltage[name])) for name in MOTOR_IDS}


def connect_elbo(port: str):
    """Connect to Elbo's seven servos after checking that no other device answers.

    The ID check, LeRobot's handshake (model number and firmware of each motor) and the
    status and voltage reads only read. If any fails, the port is closed with the torque
    left as it was. Returns the bus and each motor's (status, voltage).
    """
    from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus

    check_bus_ids(ping_bus_ids(port))
    motors = {name: Motor(motor_id, MODEL, MotorNormMode.RANGE_M100_100) for name, motor_id in MOTOR_IDS.items()}
    bus = SerialMotorsBus(port=port, motors=motors)
    try:
        bus.connect()
        health = read_health(bus)
    except BaseException:
        bus.disconnect(disable_torque=False)  # leave an unknown arm exactly as it was
        raise
    return bus, health


def _calibration_fields(calibration) -> dict:
    return {key: int(getattr(calibration, key)) for key in CALIBRATION_FIELDS}


def _values(calibration) -> tuple[int, int, int]:
    return tuple(int(getattr(calibration, key)) for key, _ in REGISTERS)


def _describe(values) -> str:
    return f"homing offset {values[0]}, EEPROM {values[1]}..{values[2]}"


def _read_back(bus, names) -> dict[str, tuple[int, int, int] | None]:
    """Each motor's calibration registers, None for a motor that did not answer."""
    try:
        stored = bus.read_calibration()
        return {name: _values(stored[name]) for name in names}
    except Exception:  # noqa: BLE001 - one silent motor fails the whole Sync Read: read one by one
        pass
    held = {}
    for name in names:
        try:
            held[name] = tuple(int(bus.read(register, name, normalize=False, num_retry=3)) for _, register in REGISTERS)
        except Exception:  # noqa: BLE001
            held[name] = None
    return held


def _lock_closed(bus, name) -> bool:
    """True unless the motor answers that its memory lock is open: with it closed, writes miss stored memory."""
    try:
        return bus.read("Lock", name, normalize=False, num_retry=3) != 0
    except Exception:  # noqa: BLE001 - unknown counts as closed
        return True


def restore(bus, previous: dict, touched: dict, before_path: Path) -> list[str]:
    """Write the previous calibration back, touched motors only, read every motor back, and say how it went.

    ``previous`` and ``touched`` map motor names to (homing offset, range_min, range_max):
    the values before this run, and the last values written in it. Every register is
    tried, with retries, whatever failed before it.
    """
    if not touched:
        return [f"No calibration register was written; the servos keep the values saved in {before_path}."]
    try:  # also reopens the memory lock, closed again on a servo that rebooted during the run
        bus.disable_torque(list(touched), num_retry=3)
    except Exception:  # noqa: BLE001 - the writes and the readback below still say what each joint holds
        pass
    unanswered = {}
    for name in touched:
        for index, (_, register) in enumerate(REGISTERS):
            try:
                bus.write(register, name, previous[name][index], normalize=False, num_retry=3)
            except Exception:  # noqa: BLE001 - carry on with the other registers and motors
                unanswered.setdefault(name, []).append(register)
    held = _read_back(bus, list(previous))

    failed = [name for name in previous if held[name] is not None and held[name] != previous[name]]
    silent = [name for name in previous if held[name] is None]
    locked = [name for name in touched if name not in failed + silent and _lock_closed(bus, name)]
    if not failed and not silent and not locked:
        return [
            f"Previous calibration restored and verified on {', '.join(touched)}. "
            f"The servos' values from before this run are saved in {before_path}."
        ]
    rerun = "rerun the calibrator with `--joint {name}` (a full calibration if there is no record yet)"
    lines = []
    if unanswered:
        lines.append("Restore writes that got no answer: " + "; ".join(
            f"{name} ({', '.join(registers)})" for name, registers in unanswered.items()
        ))
    if all(held[name] is None for name in previous):
        lines.append("RESTORE NOT VERIFIED: the bus did not answer, so nothing could be read back.")
    if verified := [name for name in touched if name not in failed + silent + locked]:
        lines.append(f"Previous calibration restored and verified on {', '.join(verified)}.")
    for name in failed:
        lines.append(
            f"RESTORE FAILED: {name} holds {_describe(held[name])}, should hold {_describe(previous[name])}, "
            f"saved in {before_path}; " + rerun.format(name=name) + "."
        )
    for name in locked:
        lines.append(
            f"RESTORE NOT VERIFIED: {name} memory lock closed, values may not survive a power cycle; "
            f"its previous values are saved in {before_path}; " + rerun.format(name=name) + "."
        )
    for name in silent:
        if name in touched:
            lines.append(
                f"RESTORE NOT VERIFIED: {name} did not answer; {name} may hold {_describe(touched[name])} "
                f"(the last values written to it) instead of {_describe(previous[name])}, saved in {before_path}; "
                + rerun.format(name=name) + "."
            )
        else:
            lines.append(f"{name} did not answer, but nothing was written to it: it should still hold its values.")
    return lines


def check(port: str, json_path: Path) -> int:
    """Compare the servos' stored calibration with the record; write nothing."""
    try:
        if not json_path.is_file():
            raise FileNotFoundError(f"--check needs a calibration record: {json_path}")
        record = json.loads(json_path.read_text())["motors"]
        validate_record(record)
        no_drive_mode = [name for name in MOTOR_IDS if "drive_mode" not in record[name]]
        bus, health = connect_elbo(port)
        try:
            stored = bus.read_calibration()
            present = {name: int(bus.read("Present_Position", name, normalize=False, num_retry=3)) for name in MOTOR_IDS}
        finally:
            bus.disconnect(disable_torque=False)  # torque stays as it was
    except Exception as error:  # noqa: BLE001 - every reason the arm could not be checked
        print(f"Could not check: {' '.join(str(error).split())}", file=sys.stderr)
        return CHECK_COULD_NOT

    matches, alarms = True, []
    print(f"Stored servo calibration compared with {json_path}:")
    if no_drive_mode:
        print(f"  Note: the record has no drive_mode for {', '.join(no_drive_mode)}; taken as 0 "
              "(a Feetech servo has no drive mode register).")
    for name, motor_id in MOTOR_IDS.items():
        item = {"drive_mode": 0, **record[name]}
        actual = _calibration_fields(stored[name])
        differences = [f"{key} servo {actual[key]} record {item[key]}" for key in CALIBRATION_FIELDS if actual[key] != item[key]]
        status, voltage = health[name]
        if status:
            alarms.append(name)
        state = f"status 0x{status:02x} ({describe_status(status)}) ALARM" if status else "status 0"
        tick = present[name] % 4096
        angle = item["direction"] * (tick - item["center_tick"]) * RAD_PER_TICK
        tail = f"{state}, {voltage / 10:.1f} V; present tick {tick:4d} ({angle:+.3f} rad)"
        if differences:
            matches = False
            print(f"  {name} (servo ID {motor_id}): MISMATCH {'; '.join(differences)}; {tail}")
        else:
            print(
                f"  {name} (servo ID {motor_id}): OK homing offset {actual['homing_offset']}, "
                f"EEPROM {actual['range_min']}..{actual['range_max']}; {tail}"
            )
    print("The servos hold the record." if matches else "The servos do NOT hold the record.")
    if alarms:
        print(f"ALARM on {', '.join(alarms)}: the calibrator refuses to write until every status is 0.")
    return 0 if matches and not alarms else 1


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
        help="Write nothing: compare the servos' stored calibration with the record and show alarms; "
        "exit 0 if all match, 1 on a mismatch or an alarm, 3 if the arm could not be checked",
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

    bus, health = connect_elbo(args.port)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    before_path = directory / f"{args.robot_id}.{stamp}.servo-before.json"
    try:
        check_status({name: status for name, (status, _) in health.items()})
        stored = bus.read_calibration()
        torque = bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
        lock = bus.sync_read("Lock", normalize=False, num_retry=3)
        if before_path.exists():
            raise FileExistsError(before_path)
        atomic_write(before_path, json.dumps({
            "schema": BEFORE_SCHEMA,
            "robot_id": args.robot_id,
            "read_at": stamp,
            "motors": {
                name: {**_calibration_fields(stored[name]), "torque_enable": int(torque[name]), "lock": int(lock[name])}
                for name in MOTOR_IDS
            },
        }, indent=4) + "\n")
    except BaseException:
        bus.disconnect(disable_torque=False)  # nothing written yet: leave the arm as it was
        raise
    print(f"Servo values before this run saved in {before_path}")

    previous = {name: _values(stored[name]) for name in selected}
    touched: dict[str, tuple[int, int, int]] = {}  # the last values written to each motor, in order of first write

    def write(name: str, values: tuple[int, int, int]) -> None:
        touched[name] = values  # before the write: a write that fails halfway still counts
        bus.write_calibration(
            {name: MotorCalibration(id=MOTOR_IDS[name], drive_mode=0, homing_offset=values[0],
                                    range_min=values[1], range_max=values[2])},
            cache=False,
        )

    updates, measurements, record = {}, {}, None
    committed, exit_code = False, 1
    try:
        bus.disable_torque()
        for name in selected:
            write(name, RESET_VALUES)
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
            print("Cancelled.")
            exit_code = 2
        else:
            check_status(
                {name: status for name, (status, _) in read_health(bus).items()},
                "not committed, the previous calibration will be restored",
            )
            bus.disable_torque(list(selected), num_retry=3)  # reopens the memory lock if a servo rebooted
            new = {name: tuple(record[name][key] for key, _ in REGISTERS) for name in selected}
            for name in selected:
                write(name, new[name])
            readback = bus.read_calibration()
            for name in selected:
                if _values(readback[name]) != new[name]:
                    raise RuntimeError(f"{name} EEPROM readback differs: {_calibration_fields(readback[name])}")
            if locked := [name for name in selected if _lock_closed(bus, name)]:
                raise CalibrationError(
                    f"memory lock closed on {', '.join(locked)} (did a servo reboot?): the new values may not "
                    "survive a power cycle, so they are not committed"
                )
            committed, exit_code = True, 0
    except KeyboardInterrupt:
        print("\nInterrupted.")
        exit_code = 130
    except CalibrationError as error:
        print(f"ERROR: {error}", file=sys.stderr)
    except Exception:  # noqa: BLE001 - reported, then the previous calibration is restored
        traceback.print_exc()

    if not committed:
        if touched:
            print("Restoring the previous calibration…", flush=True)
        try:
            outcome = restore(bus, previous, touched, before_path)
        except (KeyboardInterrupt, Exception) as error:  # noqa: BLE001 - the torque still goes off below
            detail = f" ({error})" if isinstance(error, Exception) else ""
            outcome = [
                f"RESTORE INTERRUPTED{detail}: run `--check` to see what each joint holds; joints written in this "
                f"run: {', '.join(touched) or 'none'}; their previous values are saved in {before_path}."
            ]
        for line in outcome:
            print(line, flush=True)
        if any(line.startswith("RESTORE ") for line in outcome):
            exit_code = RESTORE_NOT_VERIFIED
    torque_error = None
    try:
        bus.disconnect(disable_torque=True)
    except Exception as error:  # noqa: BLE001 - reported after the files are safe
        torque_error = error

    try:
        if committed:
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
            print(f"Servo values before:      {before_path}")
            print("Next: run `pixi run real-rviz` and check every joint direction by hand.")
    finally:  # printed even if writing the files failed
        if torque_error is not None:
            print(f"WARNING: turning the torque off at the end failed: {' '.join(str(torque_error).split())}")
            print("The motors may still hold torque: support the arm and switch its power off.")
            if committed:
                exit_code = 1
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
