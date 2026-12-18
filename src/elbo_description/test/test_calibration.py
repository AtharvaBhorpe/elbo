import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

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


def test_calibration_stops_before_touching_an_arm_with_eight_motors(tmp_path, monkeypatch):
    calls = []

    class FakeBus:
        def __init__(self, port, motors):
            pass

        def connect(self):
            calls.append("connect")

        def broadcast_ping(self, num_retry=0):
            return {motor_id: 777 for motor_id in range(1, 9)}

        def disconnect(self, disable_torque=True):
            calls.append(("disconnect", disable_torque))

        def __getattr__(self, name):  # any other bus call would change the wrong arm
            raise AssertionError(f"unexpected bus call: {name}")

    motors = ModuleType("lerobot.motors")
    motors.Motor = motors.MotorCalibration = lambda *args, **kwargs: None
    motors.MotorNormMode = SimpleNamespace(RANGE_M100_100=0)
    feetech = ModuleType("lerobot.motors.feetech")
    feetech.FeetechMotorsBus = FakeBus
    for module_name, module in (
        ("lerobot", ModuleType("lerobot")), ("lerobot.motors", motors), ("lerobot.motors.feetech", feetech),
    ):
        monkeypatch.setitem(sys.modules, module_name, module)
    monkeypatch.setattr("builtins.input", lambda prompt: "WRITE_EEPROM")
    monkeypatch.setattr(
        sys, "argv", ["calibrate", "--port", "/dev/null", "--robot-id", "elbo", "--calibration-dir", str(tmp_path)]
    )

    with pytest.raises(cc.CalibrationError, match="ID 8"):
        cli.main()
    assert calls == ["connect", ("disconnect", False)]
    assert list(tmp_path.iterdir()) == []


@pytest.fixture
def files(tmp_path):
    """Return a checker that edits valid files before it checks them."""
    state, control, limits = cc.write_ros_files(tmp_path, "elbo", _full_record())

    def check(config=state, edit_joints=None, edit_limits=None):
        for path, key, edit in ((config, "joints", edit_joints), (limits, "joint_limits", edit_limits)):
            if edit:
                data = yaml.safe_load(path.read_text())
                edit(data[key])
                path.write_text(yaml.safe_dump(data))
        cc.check_hardware_files(str(config), str(limits))

    check.state, check.control, check.limits = state, control, limits
    return check


def test_written_files_pass_the_hardware_check(files):
    files(files.state)
    files(files.control)


@pytest.mark.parametrize(
    "edit",
    [
        lambda joints: joints.update(joint_7={"id": 7, "center_tick": 2048, "direction": 1}),
        lambda joints: joints.pop("joint_4"),
        lambda joints: joints["gripper"].update(id=8),
        lambda joints: joints["joint_2"].update(id=1),
        lambda joints: joints["joint_2"].pop("id"),
    ],
)
def test_wrong_motors_fail_the_hardware_check(files, edit):
    with pytest.raises(cc.CalibrationError):
        files(edit_joints=edit)


@pytest.mark.parametrize(
    "edit",
    [
        lambda limits: limits["joint_2"].update(lower=-1.6122),
        lambda limits: limits["joint_3"].update(upper=1.7533),
        lambda limits: limits["gripper"].update(upper=2.5),
        lambda limits: limits["joint_1"].update(lower=1.0, upper=0.5),
        lambda limits: limits["joint_1"].update(lower=float("nan")),
        lambda limits: limits["joint_1"].pop("lower"),
        lambda limits: limits.pop("gripper"),
        lambda limits: limits.update(joint_7={"lower": -1.0, "upper": 1.0}),
    ],
)
def test_unsafe_limits_fail_the_hardware_check(files, edit):
    with pytest.raises(cc.CalibrationError):
        files(edit_limits=edit)


@pytest.mark.parametrize("text", ["", "joints: 3\n", "joint_limits: [\n"])
def test_unreadable_files_fail_the_hardware_check(files, text):
    files.state.write_text(text)
    with pytest.raises(cc.CalibrationError):
        files()
