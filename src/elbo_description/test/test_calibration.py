import json
import sys
from pathlib import Path

import feetech_sim
import pytest
import yaml

from elbo_description import calibrate as cli
from elbo_description import calibration as cc

PACKAGE = Path(__file__).resolve().parents[1]
RPT = cc.RAD_PER_TICK


def _angle(item, present_tick):
    return item["direction"] * (present_tick - item["center_tick"]) * RPT


def _present(item, raw_tick):
    return (raw_tick - item["homing_offset"]) % 4096


def test_unwrap_follows_motion_across_the_encoder_boundary():
    value = 4000
    for raw in (4050, 4095, 10, 200, 4090, 3900):
        value = cc.unwrap(value, raw)
    assert value == 3900
    assert cc.unwrap(4090, 5) == 4101
    assert cc.unwrap(5, 4090) == -6


def test_homing_offset_stays_inside_the_sign_magnitude_register():
    assert cc.homing_offset_for(2048) == 0
    assert cc.homing_offset_for(100) == 100 - 2048
    assert cc.homing_offset_for(4000) == 4000 - 2048
    assert abs(cc.homing_offset_for(0)) <= cc.MAX_HOMING_OFFSET


@pytest.mark.parametrize("direction", [1, -1])
@pytest.mark.parametrize("name", cc.ARM_JOINTS)
def test_stop_method_finds_zero_and_keeps_the_limits(name, direction):
    lower, upper = cc.STOP_ANGLES[name]
    zero_raw = 3000  # arbitrary mounting angle; travel may cross tick 0
    positive = zero_raw + direction * round(upper / RPT)
    negative = zero_raw + direction * round(lower / RPT)
    item = cc.calibrate_arm_joint(name, cc.Measurement(positive, negative), margin_ticks=0)

    assert item["direction"] == direction
    assert item["warnings"] == []
    assert _angle(item, _present(item, zero_raw % 4096)) == pytest.approx(0.0, abs=2 * RPT)
    assert item["lower"] == pytest.approx(max(lower, cc.CANONICAL_LIMITS[name][0]), abs=2 * RPT)
    assert item["upper"] == pytest.approx(min(upper, cc.CANONICAL_LIMITS[name][1]), abs=2 * RPT)
    assert 0 <= item["range_min"] < item["range_max"] <= 4095
    # The middle of the travel lands near tick 2048 after the offset.
    assert _present(item, ((positive + negative) // 2) % 4096) in (2047, 2048, 2049)


def test_pose_method_uses_the_held_zero_and_reports_cad_mismatch():
    item = cc.calibrate_arm_joint("joint_2", cc.Measurement(positive_stop=1550, negative_stop=3550, zero=2550), 0)
    assert item["direction"] == -1
    assert item["zero_method"] == "pose"
    assert item["lower"] == pytest.approx(-(3550 - 2550) * RPT)
    assert item["upper"] == pytest.approx((2550 - 1550) * RPT)

    shifted = cc.calibrate_arm_joint("joint_2", cc.Measurement(1550, 3550, zero=1700), 0)
    assert any("CAD model expects" in warning for warning in shifted["warnings"])


def test_margin_keeps_limits_inside_the_stops():
    item = cc.calibrate_arm_joint("joint_1", cc.Measurement(3010, 990))
    assert item["lower"] > -1.5509
    assert item["upper"] < 1.5509
    assert item["range_min"] == _present(item, 990) + cc.DEFAULT_MARGIN_TICKS
    assert item["range_max"] == _present(item, 3010) - cc.DEFAULT_MARGIN_TICKS


@pytest.mark.parametrize(
    "measurement, message",
    [
        (cc.Measurement(2000, 2050), "moved only"),
        (cc.Measurement(0, 4096), "full turn"),
        (cc.Measurement(3000, 1000, zero=500), "not between"),
    ],
)
def test_bad_sweeps_are_rejected(measurement, message):
    with pytest.raises(cc.CalibrationError, match=message):
        cc.calibrate_arm_joint("joint_1", measurement)


def test_short_travel_warns():
    item = cc.calibrate_arm_joint("joint_1", cc.Measurement(2600, 1500))
    assert any("differs from the CAD travel" in warning for warning in item["warnings"])


@pytest.mark.parametrize("direction", [1, -1])
def test_gripper_is_zero_when_open_and_positive_when_closed(direction):
    closed_raw = 1000
    opened_raw = closed_raw - direction * 1600
    item = cc.calibrate_gripper(cc.Measurement(positive_stop=closed_raw, negative_stop=opened_raw))
    closed = _angle(item, _present(item, closed_raw % 4096))
    assert closed == pytest.approx(2.2028, abs=2 * RPT)
    assert item["lower"] < 0 < item["upper"]
    assert item["upper"] == pytest.approx(closed + cc.GRIPPER_TOLERANCE_TICKS * RPT)
    assert item["warnings"] == []


def test_short_gripper_travel_warns_about_the_srdf_state():
    item = cc.calibrate_gripper(cc.Measurement(positive_stop=2500, negative_stop=1500))
    assert item["upper"] < 2.2028
    assert "SRDF" in item["warnings"][0]


def _full_record():
    record = {}
    for name in cc.MOTOR_IDS:
        item = cc.calibrate(name, cc.Measurement(3000, 1200))
        item.pop("warnings")
        record[name] = item
    return record


def test_written_files_match_the_hardware_plugin_format(tmp_path):
    record = _full_record()
    state, control, limits = cc.write_ros_files(tmp_path, "elbo", record)
    import yaml

    state_data = yaml.safe_load(state.read_text())["joints"]
    control_data = yaml.safe_load(control.read_text())["joints"]
    limit_data = yaml.safe_load(limits.read_text())["joint_limits"]
    assert list(state_data) == list(cc.MOTOR_IDS)
    assert set(state_data["joint_3"]) == {"id", "center_tick", "direction"}
    assert control_data["gripper"]["protection_current"] == 250
    assert control_data["joint_1"]["d_coefficient"] == 0
    assert "protection_current" not in control_data["joint_1"]
    for name in cc.MOTOR_IDS:
        assert control_data[name]["id"] == cc.MOTOR_IDS[name]
        assert limit_data[name]["lower"] == pytest.approx(record[name]["lower"])


def test_partial_update_keeps_other_motors():
    record = _full_record()
    updated = cc.calibrate("joint_5", cc.Measurement(3500, 500))
    updated.pop("warnings")
    merged = cc.merge_record(record, {"joint_5": updated})
    cc.validate_record(merged)
    assert merged["joint_5"] == updated
    assert merged["joint_1"] == record["joint_1"]
    with pytest.raises(cc.CalibrationError):
        cc.validate_record({"joint_1": record["joint_1"]})


def test_cli_hints_cover_every_motor():
    assert list(cli.POSITIVE_HINTS) == list(cc.MOTOR_IDS)
    assert list(cli.NEGATIVE_HINTS) == list(cc.MOTOR_IDS)


def test_motor_ids_are_one_to_seven():
    assert cc.MOTOR_IDS == {
        "joint_1": 1, "joint_2": 2, "joint_3": 3, "joint_4": 4, "joint_5": 5, "joint_6": 6, "gripper": 7,
    }


def test_limits_match_the_yaml():
    data = yaml.safe_load((PACKAGE / "config" / "canonical_joint_limits.yaml").read_text())["joint_limits"]
    assert data == {name: {"lower": low, "upper": high} for name, (low, high) in cc.CANONICAL_LIMITS.items()}


def test_stop_angles_differ_only_where_the_meshes_touch():
    assert cc.STOP_ANGLES["joint_2"] == (-1.575, 1.623)
    assert cc.STOP_ANGLES["joint_3"] == (-1.728, 1.649)
    for name in ("joint_1", "joint_4", "joint_5", "joint_6"):
        assert cc.STOP_ANGLES[name] == cc.CANONICAL_LIMITS[name]


@pytest.mark.parametrize("direction", [1, -1])
def test_wide_travel_is_clamped_to_the_collision_limits(direction):
    measurement = cc.Measurement(2048 + direction * 1150, 2048 - direction * 1150, zero=2048)
    item = cc.calibrate_arm_joint("joint_2", measurement, 0)
    assert (item["lower"], item["upper"]) == (-1.5707, 1.6122)
    low, high = sorted(_angle(item, tick) for tick in (item["range_min"], item["range_max"]))
    assert -1.5707 <= low < -1.5707 + RPT
    assert 1.6122 - RPT < high <= 1.6122


def test_bus_check_rejects_other_arms():
    cc.check_bus_ids(range(1, 8))
    with pytest.raises(cc.CalibrationError, match="ID 8"):
        cc.check_bus_ids(range(1, 9))
    with pytest.raises(cc.CalibrationError, match="missing.*7"):
        cc.check_bus_ids(range(1, 7))




def test_broadcast_ping_replies_are_parsed_and_garbage_is_refused():
    def reply(motor_id, error=0):
        body = bytes([motor_id, 2, error])
        return b"\xff\xff" + body + bytes([~sum(body) & 0xFF])

    assert cc.parse_ping_replies(reply(1) + reply(2, 0x20) + reply(8)) == {1: 0, 2: 0x20, 8: 0}
    assert cc.parse_ping_replies(b"") == {}
    with pytest.raises(cc.CalibrationError, match="garbled"):
        cc.parse_ping_replies(reply(1) + b"\xff\xff\x02\x02\x00\x00")  # bad checksum
    with pytest.raises(cc.CalibrationError, match="garbled"):
        cc.parse_ping_replies(reply(1)[:-2])  # cut short
    with pytest.raises(cc.CalibrationError, match="garbled"):
        cc.parse_ping_replies(b"\x00" + reply(1))  # stray byte
    with pytest.raises(cc.CalibrationError, match="ID 3 answered twice"):
        cc.parse_ping_replies(reply(3) + reply(3))


def test_alarm_bits_are_named_and_refused():
    assert cc.describe_status(0x01) == "input voltage"
    assert cc.describe_status(0x21) == "input voltage, overload"
    assert cc.describe_status(0x10) == "bit 4"
    cc.check_status({name: 0 for name in cc.MOTOR_IDS})
    with pytest.raises(cc.CalibrationError, match=r"joint_3 \(servo ID 3\): status 0x05 \(input voltage, overheat\)"):
        cc.check_status({**{name: 0 for name in cc.MOTOR_IDS}, "joint_3": 0x05})
    with pytest.raises(cc.CalibrationError, match="power off and on"):
        cc.check_status({**{name: 0 for name in cc.MOTOR_IDS}, "joint_3": 0x05})


# The calibrator against the installed LeRobot and simulated servos ----------------
# feetech_sim puts seven simulated STS3215 servos behind a pseudo-terminal: the real
# LeRobot bus and rustypot talk to them byte for byte, and no real port is opened.

FIXTURE = Path(__file__).resolve().parent / "fixtures" / "lerobot_0_6_1_feetech.yaml"
# The calibration already stored in the simulated servos (synthetic values).
STORED = {
    "joint_1": (10, 40, 4000), "joint_2": (-20, 50, 4010), "joint_3": (300, 60, 4020), "joint_4": (-400, 70, 4030),
    "joint_5": (5, 80, 4040), "joint_6": (-6, 90, 4050), "gripper": (700, 100, 4060),
}
RESET = (0, 0, 4095)


def _sign_magnitude(offset):
    return abs(offset) | (0x800 if offset < 0 else 0)


def _store(sim, calibration):
    for name, (offset, low, high) in calibration.items():
        servo = sim.servos[cc.MOTOR_IDS[name]]
        servo.set("Homing_Offset", _sign_magnitude(offset))
        servo.set("Min_Position_Limit", low)
        servo.set("Max_Position_Limit", high)


def _stored_registers(sim):
    """What each servo would come back with after a power cycle."""
    return {name: tuple(int.from_bytes(sim.servos[motor_id].stored[a : a + 2], "little") for a in (31, 9, 11))
            for name, motor_id in cc.MOTOR_IDS.items()}


def _registers(sim):
    return {
        name: tuple(sim.servos[motor_id].get(r) for r in ("Homing_Offset", "Min_Position_Limit", "Max_Position_Limit"))
        for name, motor_id in cc.MOTOR_IDS.items()
    }


def _raw(calibration):
    return {name: (_sign_magnitude(offset), low, high) for name, (offset, low, high) in calibration.items()}


def _only_reads(sim):
    return {packet[0] for packet in sim.packets()} <= feetech_sim.READ_ONLY_INSTRUCTIONS


def _before_file(directory):
    files = list(directory.glob("elbo.*.servo-before.json"))
    assert len(files) == 1, files
    return files[0]


@pytest.fixture
def arm():
    with feetech_sim.chain() as sim:
        _store(sim, STORED)
        yield sim


@pytest.fixture
def run(monkeypatch, tmp_path):
    """Run the calibrator on a simulated arm with typed answers; every joint swings 1200..3000.

    ``answers`` are typed in order; an exception class in it is raised at that prompt, as
    Ctrl-C raises KeyboardInterrupt. ``on_sweep`` maps a joint to a function called with
    the simulator when that joint's sweep starts, to break the bus or press Ctrl-C there.
    """

    def run_calibrator(sim, answers, *args, on_sweep=None):
        answers = list(answers)
        prompts = []

        def answer(prompt):
            prompts.append((prompt, len(sim.log)))
            value = answers.pop(0)
            if isinstance(value, type) and issubclass(value, BaseException):
                raise value
            return value

        def sweep(read_tick, start, label):
            if on_sweep and label in on_sweep and start != 3000:
                on_sweep[label](sim)
            read_tick()  # a real Present_Position read
            return 3000 if start != 3000 else 1200

        monkeypatch.setattr("builtins.input", answer)
        monkeypatch.setattr(cli, "_wait_enter_while_sampling", sweep)
        monkeypatch.setattr(
            sys, "argv",
            ["calibrate", "--port", sim.port, "--robot-id", "elbo", "--calibration-dir", str(tmp_path), *args],
        )
        run_calibrator.prompts = prompts
        return cli.main()

    return run_calibrator


def _interrupt(sim):
    raise KeyboardInterrupt


ACCEPT_ALL = ["y"] * len(cc.MOTOR_IDS)
FULL_RUN = ["WRITE_EEPROM", *ACCEPT_ALL, "WRITE_CALIBRATION"]


def test_installed_lerobot_sends_the_same_packets_as_0_6_1():
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode, SerialMotorsBus

    expected = yaml.safe_load(FIXTURE.read_text())
    assert expected["lerobot_version"] == "0.6.1"
    actual = feetech_sim.record_bus_behaviour(SerialMotorsBus, Motor, MotorNormMode, MotorCalibration)
    assert [call["call"] for call in actual["calls"]] == [call["call"] for call in expected["calls"]]
    for mine, theirs in zip(actual["calls"], expected["calls"], strict=True):
        assert mine["result"] == theirs["result"], mine["call"]
        assert feetech_sim.writes_of(mine["packets"]) == feetech_sim.writes_of(theirs["packets"]), mine["call"]
        assert feetech_sim.reads_of(mine["packets"]) == feetech_sim.reads_of(theirs["packets"]), mine["call"]
        assert {packet[0] for packet in mine["packets"]} <= {"PING", "READ", "SYNC_READ", "WRITE"}, mine["call"]


def test_installed_lerobot_ignores_alarm_bits_that_0_6_1_raised_on():
    """The known difference: why the calibrator reads the Status register itself."""
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode, SerialMotorsBus

    expected = yaml.safe_load(FIXTURE.read_text())["alarm_replies"]
    actual = feetech_sim.record_bus_behaviour(SerialMotorsBus, Motor, MotorNormMode, MotorCalibration)["alarm_replies"]
    assert [entry.get("raised") for entry in expected] == ["RuntimeError"] * 4
    assert [entry.get("raised") for entry in actual] == [None] * 4


def test_full_calibration_writes_the_record_and_keeps_the_servos_values_from_before(arm, run, tmp_path, capsys):
    assert run(arm, FULL_RUN) == 0

    record = json.loads((tmp_path / "elbo.json").read_text())["motors"]
    expected = {name: (item["homing_offset"], item["range_min"], item["range_max"]) for name, item in record.items()}
    assert _registers(arm) == _raw(expected)
    assert expected == {name: tuple(cc.calibrate(name, cc.Measurement(3000, 1200))[k]
                                    for k in ("homing_offset", "range_min", "range_max")) for name in cc.MOTOR_IDS}
    assert all(arm.servos[motor_id].get("Torque_Enable") == 0 for motor_id in cc.MOTOR_IDS.values())
    assert {path.name for path in tmp_path.glob("elbo.*.yaml")} == {
        "elbo.state.yaml", "elbo.control.yaml", "elbo.joint_limits.yaml",
    }
    before = json.loads(_before_file(tmp_path).read_text())["motors"]
    assert {name: (m["homing_offset"], m["range_min"], m["range_max"]) for name, m in before.items()} == STORED
    assert _before_file(tmp_path).name in capsys.readouterr().out


def test_the_servos_values_are_saved_before_the_first_write(arm, run, tmp_path):
    seen = []
    arm.on_write = lambda servo, address, data: seen.append(list(tmp_path.glob("elbo.*.servo-before.json")))
    assert run(arm, FULL_RUN) == 0
    assert seen and seen[0] != []


def test_nothing_reaches_the_bus_before_write_eeprom(arm, run, tmp_path):
    assert run(arm, ["no"]) == 2
    assert arm.log == []
    assert list(tmp_path.iterdir()) == []

    assert run(arm, FULL_RUN) == 0
    assert run.prompts[0][0].startswith("Type WRITE_EEPROM")
    assert run.prompts[0][1] == 0  # no packet at all had been sent when the question was asked


def test_a_run_stopped_before_any_write_does_not_say_it_is_restoring(arm, run, monkeypatch, capsys):
    from lerobot.motors import SerialMotorsBus

    def first_torque_off_interrupted(self, motors=None, num_retry=0):
        if num_retry == 0:
            raise KeyboardInterrupt

    monkeypatch.setattr(SerialMotorsBus, "disable_torque", first_torque_off_interrupted)
    assert run(arm, ["WRITE_EEPROM"]) == 130
    out = capsys.readouterr().out
    assert "No calibration register was written" in out and "Restoring" not in out


def _mute_reads(motor_id):
    def setup(sim):
        sim.servos[motor_id].answers_reads = False
    return setup


@pytest.mark.parametrize(
    "ids, setup, error, message",
    [
        (range(1, 9), None, cc.CalibrationError, "ID 8"),
        ([1, 2, 3, 4, 5, 6, 7, 12], None, cc.CalibrationError, "ID 12"),
        (range(1, 9), _mute_reads(8), cc.CalibrationError, "ID 8"),  # answers the ping, never a read
        (range(1, 7), None, cc.CalibrationError, "missing motor IDs: 7"),
        ([1, 2, 4, 5, 6, 7], None, cc.CalibrationError, "missing motor IDs: 3"),
        (range(1, 8), _mute_reads(3), RuntimeError, "Missing motor IDs"),
        (range(1, 8), lambda sim: sim.servos[3].set("Model_Number", 1284), RuntimeError, "incorrect model numbers"),
        (range(1, 8), lambda sim: sim.servos[3].alarm(0x01), cc.CalibrationError, r"joint_3.*input voltage"),
        (range(1, 8), lambda sim: sim.servos[6].set("Status", 0x20), cc.CalibrationError, r"joint_6.*overload"),
    ],
)
def test_an_arm_that_is_not_elbo_or_has_an_alarm_is_left_exactly_as_it_was(run, tmp_path, ids, setup, error, message):
    with feetech_sim.chain(ids) as sim:
        if setup:
            setup(sim)
        before = [bytes(servo.memory) for servo in sim.servos.values()]
        with pytest.raises(error, match=message):
            run(sim, ["WRITE_EEPROM"])
        assert _only_reads(sim)
        assert [bytes(servo.memory) for servo in sim.servos.values()] == before
    assert list(tmp_path.iterdir()) == []


def _assert_restored(sim, tmp_path, out):
    assert _registers(sim) == _raw(STORED)
    assert "previous calibration restored and verified" in out.lower()
    assert _before_file(tmp_path).name in out
    assert not (tmp_path / "elbo.json").exists()


def test_ctrl_c_midway_restores_and_verifies_the_previous_calibration(arm, run, tmp_path, capsys):
    assert run(arm, ["WRITE_EEPROM", "y", "y"], on_sweep={"joint_3": _interrupt}) == 130
    assert any(p[:3] == ["WRITE", 1, 31] and p[3:] == [0, 0] for p in arm.packets())  # joint_1 was reset
    _assert_restored(arm, tmp_path, capsys.readouterr().out)


def test_ctrl_c_at_write_calibration_restores_and_verifies(arm, run, tmp_path, capsys):
    assert run(arm, ["WRITE_EEPROM", *ACCEPT_ALL, KeyboardInterrupt]) == 130
    _assert_restored(arm, tmp_path, capsys.readouterr().out)


def test_declining_write_calibration_restores_and_verifies(arm, run, tmp_path, capsys):
    assert run(arm, ["WRITE_EEPROM", *ACCEPT_ALL, "no"]) == 2
    _assert_restored(arm, tmp_path, capsys.readouterr().out)


def test_a_readback_mismatch_fails_and_restores_the_previous_calibration(arm, run, tmp_path, capsys):
    arm.servos[5].ignored.add("Max_Position_Limit")  # acknowledges the write, keeps its old value
    assert run(arm, FULL_RUN) == 1
    captured = capsys.readouterr()
    assert "joint_5 EEPROM readback differs" in captured.err
    _assert_restored(arm, tmp_path, captured.out)


def test_an_alarm_before_the_final_write_stops_it_and_restores(arm, run, tmp_path, capsys):
    run_result = run(arm, FULL_RUN, on_sweep={"gripper": lambda sim: sim.servos[4].alarm(0x08)})
    assert run_result == 1
    captured = capsys.readouterr()
    assert "joint_4" in captured.err and "overcurrent" in captured.err
    assert "nothing written" not in captured.err and "power off and on" in captured.err
    assert "will be restored" in captured.err
    _assert_restored(arm, tmp_path, captured.out)


def test_a_dead_bus_says_which_joints_were_touched_and_where_the_old_values_are(arm, run, tmp_path, capsys):
    def die_then_ctrl_c(sim):
        sim.die()
        raise KeyboardInterrupt

    assert run(arm, ["WRITE_EEPROM", "y", "y"], on_sweep={"joint_3": die_then_ctrl_c}) == 4
    out = capsys.readouterr().out
    before = _before_file(tmp_path)
    assert "RESTORE NOT VERIFIED" in out and "the bus did not answer" in out and before.name in out
    for name in ("joint_1", "joint_2", "joint_3"):
        assert f"{name} may hold homing offset 0, EEPROM 0..4095" in out
    assert "joint_4 may hold" not in out
    assert _registers(arm) == {**_raw(STORED), "joint_1": RESET, "joint_2": RESET, "joint_3": RESET}
    saved = json.loads(before.read_text())["motors"]
    assert {name: (m["homing_offset"], m["range_min"], m["range_max"]) for name, m in saved.items()} == STORED


def test_one_dead_servo_does_not_stop_the_restore_of_the_others(arm, run, tmp_path, capsys):
    def servo_2_dies(sim):
        sim.servos[2].dead = True
        raise KeyboardInterrupt

    assert run(arm, ["WRITE_EEPROM", "y", "y"], on_sweep={"joint_3": servo_2_dies}) == 4
    out = capsys.readouterr().out
    assert _registers(arm) == {**_raw(STORED), "joint_2": RESET}
    assert "RESTORE NOT VERIFIED: joint_2" in out and "--joint joint_2" in out
    assert "verified on joint_1, joint_3" in out


def test_a_restore_that_does_not_stick_is_reported_per_joint(arm, run, tmp_path, capsys):
    def servo_2_stops_storing_offsets(sim):
        sim.servos[2].ignored.add("Homing_Offset")
        raise KeyboardInterrupt

    assert run(arm, ["WRITE_EEPROM", "y", "y"], on_sweep={"joint_3": servo_2_stops_storing_offsets}) == 4
    out = capsys.readouterr().out
    assert ("RESTORE FAILED: joint_2 holds homing offset 0, EEPROM 50..4010, "
            "should hold homing offset -20, EEPROM 50..4010") in out
    assert _before_file(tmp_path).name in out and "--joint joint_2" in out


def test_ctrl_c_during_the_restore_still_names_the_touched_joints_and_the_file(arm, run, tmp_path, monkeypatch, capsys):
    from lerobot.motors import SerialMotorsBus

    def interrupted(self, *args, num_retry=0, **kwargs):
        if num_retry == 3:  # the restore's writes ask for 3 retries
            raise KeyboardInterrupt
        return real(self, *args, num_retry=num_retry, **kwargs)

    real = SerialMotorsBus.write
    monkeypatch.setattr(SerialMotorsBus, "write", interrupted)
    assert run(arm, ["WRITE_EEPROM", "y", "y"], on_sweep={"joint_3": _interrupt}) == 4
    out = capsys.readouterr().out
    assert "RESTORE INTERRUPTED" in out and "joint_1, joint_2, joint_3" in out and _before_file(tmp_path).name in out
    assert all(arm.servos[motor_id].get("Torque_Enable") == 0 for motor_id in cc.MOTOR_IDS.values())


def test_files_are_written_when_the_calibration_was_committed_but_torque_off_fails(arm, run, tmp_path, monkeypatch, capsys):
    from lerobot.motors import SerialMotorsBus

    real = SerialMotorsBus.disable_torque

    def failing_at_disconnect(self, motors=None, num_retry=0):
        if num_retry == 5:  # disconnect(disable_torque=True) asks for 5 retries
            raise ConnectionError("Failed to disable torque (simulated)")
        return real(self, motors, num_retry)

    monkeypatch.setattr(SerialMotorsBus, "disable_torque", failing_at_disconnect)
    assert run(arm, FULL_RUN) == 1
    record = json.loads((tmp_path / "elbo.json").read_text())["motors"]
    assert _registers(arm) == _raw({n: (i["homing_offset"], i["range_min"], i["range_max"]) for n, i in record.items()})
    assert (tmp_path / "elbo.control.yaml").exists()
    out = capsys.readouterr().out
    assert "torque" in out.lower() and "Failed to disable torque (simulated)" in out


def _reboot(motor_id, then=None):
    def act(sim):
        sim.servos[motor_id].reboot()  # a brown-out: stored values back, memory locked again
        if then:
            raise then
    return act


def test_the_simulated_lock_keeps_stored_memory_while_it_is_closed():
    with feetech_sim.chain([1]) as sim:
        servo = sim.servos[1]
        servo.memory[31:33] = b"\x05\x00"  # as a write with Lock=1 would leave it
        servo.reboot()
        assert servo.get("Homing_Offset") == 0 and servo.get("Lock") == 1


def test_the_restore_reaches_stored_memory_after_a_servo_rebooted(arm, run, tmp_path, capsys):
    assert run(arm, ["WRITE_EEPROM", "y", "y"], on_sweep={"joint_3": _reboot(2, KeyboardInterrupt)}) == 130
    _assert_restored(arm, tmp_path, capsys.readouterr().out)
    assert _stored_registers(arm) == _raw(STORED)


def test_the_commit_reaches_stored_memory_after_a_servo_rebooted(arm, run, tmp_path):
    assert run(arm, FULL_RUN, on_sweep={"gripper": _reboot(2)}) == 0
    record = json.loads((tmp_path / "elbo.json").read_text())["motors"]
    expected = _raw({n: (i["homing_offset"], i["range_min"], i["range_max"]) for n, i in record.items()})
    assert _stored_registers(arm) == _registers(arm) == expected


def test_the_restore_outcome_is_printed_before_an_interrupted_torque_off(arm, run, monkeypatch, capsys):
    from lerobot.motors import SerialMotorsBus

    def slow_torque_off(self, disable_torque=True):
        raise KeyboardInterrupt

    monkeypatch.setattr(SerialMotorsBus, "disconnect", slow_torque_off)
    with pytest.raises(KeyboardInterrupt):
        run(arm, ["WRITE_EEPROM", *ACCEPT_ALL, "no"])
    out = capsys.readouterr().out
    assert out.index("Restoring the previous calibration") < out.index("restored and verified")


def test_an_error_in_the_restore_still_gives_an_outcome_and_turns_the_torque_off(arm, run, monkeypatch, capsys):
    def broken(*args):
        raise RuntimeError("restore broke (simulated)")

    monkeypatch.setattr(cli, "restore", broken)
    assert run(arm, ["WRITE_EEPROM", *ACCEPT_ALL, "no"]) == 4
    assert "RESTORE INTERRUPTED (restore broke (simulated))" in capsys.readouterr().out
    assert arm.packets()[-1] == ["WRITE", 7, 55, 0]  # disconnect(disable_torque=True) ran


def test_a_lock_left_closed_by_a_failed_torque_off_is_not_reported_as_restored(arm, run, monkeypatch, capsys):
    from lerobot.motors import SerialMotorsBus

    def unlock_misses(self, motors=None, num_retry=0):
        raise ConnectionError("no answer to the torque write (simulated)")

    def reboot_then_miss_unlocks(sim):
        sim.servos[2].reboot()
        monkeypatch.setattr(SerialMotorsBus, "disable_torque", unlock_misses)  # commit and restore unlocks miss

    assert run(arm, FULL_RUN, on_sweep={"gripper": reboot_then_miss_unlocks}) == 4
    out = capsys.readouterr().out
    assert "RESTORE NOT VERIFIED: joint_2 memory lock closed" in out
    assert "joint_2" not in out.split("restored and verified on ")[1].split(".")[0]
    stored, working = _stored_registers(arm)["joint_2"], _registers(arm)["joint_2"]
    assert working == _raw(STORED)["joint_2"] != stored  # the hazard: readback fine, gone after a power cycle


def test_a_reboot_between_the_unlock_and_the_commit_writes_is_not_committed(arm, run, tmp_path, monkeypatch, capsys):
    from lerobot.motors import SerialMotorsBus

    real = SerialMotorsBus.disable_torque
    rebooted = []

    def reboot_after_the_commit_unlock(self, motors=None, num_retry=0):
        real(self, motors, num_retry)
        if num_retry == 3 and not rebooted:
            rebooted.append(arm.servos[2].reboot())

    monkeypatch.setattr(SerialMotorsBus, "disable_torque", reboot_after_the_commit_unlock)
    assert run(arm, FULL_RUN) == 1
    captured = capsys.readouterr()
    assert "memory lock closed on joint_2" in captured.err
    _assert_restored(arm, tmp_path, captured.out)
    assert _stored_registers(arm) == _raw(STORED)


def test_the_torque_warning_survives_a_failure_to_write_the_files(arm, run, monkeypatch, capsys):
    from lerobot.motors import SerialMotorsBus

    real = SerialMotorsBus.disable_torque

    def failing_at_disconnect(self, motors=None, num_retry=0):
        if num_retry == 5:
            raise ConnectionError("Failed to disable torque (simulated)")
        return real(self, motors, num_retry)

    def no_disk(*args):
        raise OSError("disk full (simulated)")

    monkeypatch.setattr(SerialMotorsBus, "disable_torque", failing_at_disconnect)
    monkeypatch.setattr(cli, "write_ros_files", no_disk)
    with pytest.raises(OSError, match="disk full"):
        run(arm, FULL_RUN)
    assert "Failed to disable torque (simulated)" in capsys.readouterr().out


def _write_record(directory, calibration, drop=()):
    record = {}
    for name, (offset, low, high) in calibration.items():
        item = cc.calibrate(name, cc.Measurement(3000, 1200))
        item.pop("warnings")
        item.update(homing_offset=offset, range_min=low, range_max=high)
        for key in drop:
            item.pop(key)
        record[name] = item
    (directory / "elbo.json").write_text(
        json.dumps({"schema": cli.SCHEMA, "robot_id": "elbo", "motors": record})
    )


def test_check_reads_only_and_passes_when_the_servos_hold_the_record(arm, run, tmp_path, capsys):
    _write_record(tmp_path, STORED)
    files = sorted(tmp_path.iterdir())
    assert run(arm, [], "--check") == 0
    assert run.prompts == []
    assert _only_reads(arm)
    assert all(arm.servos[motor_id].get("Torque_Enable") == 1 for motor_id in cc.MOTOR_IDS.values())
    assert sorted(tmp_path.iterdir()) == files
    lines = [line for line in capsys.readouterr().out.splitlines() if "servo ID" in line]
    assert len(lines) == 7
    assert all(" OK " in line and "status 0" in line and "12.0 V" in line for line in lines)


def test_check_fails_on_a_motor_that_differs_from_the_record(arm, run, tmp_path, capsys):
    _write_record(tmp_path, STORED)
    _store(arm, {"joint_4": (-400, 71, 4030)})
    assert run(arm, [], "--check") == 1
    assert _only_reads(arm)
    out = capsys.readouterr().out
    assert "joint_4" in out and "MISMATCH" in out and "range_min" in out


def test_check_fails_on_an_alarm_and_names_it(arm, run, tmp_path, capsys):
    _write_record(tmp_path, STORED)
    arm.servos[6].alarm(0x20)
    arm.servos[6].set("Present_Voltage", 71)
    assert run(arm, [], "--check") == 1
    assert _only_reads(arm)
    line = next(line for line in capsys.readouterr().out.splitlines() if "joint_6" in line)
    assert "status 0x20 (overload)" in line and "7.1 V" in line


def test_check_takes_a_record_without_drive_mode_as_zero_and_says_so(arm, run, tmp_path, capsys):
    _write_record(tmp_path, STORED, drop=("drive_mode",))
    assert run(arm, [], "--check") == 0
    assert "no drive_mode" in capsys.readouterr().out


@pytest.mark.parametrize(
    "ids, setup, message",
    [
        (range(1, 9), None, "ID 8"),
        (range(1, 8), lambda sim: sim.servos[2].__setattr__("answers_reads", False), "Missing motor IDs"),
        ([], None, "missing motor IDs"),
    ],
)
def test_check_says_in_one_line_when_it_could_not_check(run, tmp_path, capsys, ids, setup, message):
    _write_record(tmp_path, STORED)
    with feetech_sim.chain(ids) as sim:
        if setup:
            setup(sim)
        assert run(sim, [], "--check") == 3
        assert _only_reads(sim)
    captured = capsys.readouterr()
    assert "Traceback" not in captured.err
    lines = [line for line in captured.err.splitlines() if line.strip()]
    assert len(lines) == 1 and lines[0].startswith("Could not check:") and message in lines[0]


def test_check_without_a_port_or_a_record_could_not_check(arm, run, tmp_path, monkeypatch, capsys):
    assert run(arm, [], "--check") == 3  # no record
    assert arm.log == []
    _write_record(tmp_path, STORED)
    monkeypatch.setattr(arm, "port", str(tmp_path / "no-such-port"))
    assert run(arm, [], "--check") == 3
    err = capsys.readouterr().err
    assert "Traceback" not in err and err.count("Could not check:") == 2


def test_check_compares_every_motor(arm, run):
    with pytest.raises(SystemExit) as stop:
        run(arm, [], "--check", "--joint", "joint_1")
    assert stop.value.code == 2
    assert arm.log == []
