import importlib.util
from pathlib import Path

import pytest

from elbo_description import calibration as cc


PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH = PACKAGE / "launch" / "real.launch.py"
SPEC = importlib.util.spec_from_file_location("real_launch", LAUNCH)
real_launch = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(real_launch)


def _calibration(directory):
    record = {name: cc.calibrate(name, cc.Measurement(3000, 1200)) for name in cc.MOTOR_IDS}
    return cc.write_ros_files(directory, "elbo", record)


def test_real_launch_refuses_an_elrobot_calibration(tmp_path):
    state, _, limits = _calibration(tmp_path)
    state.write_text(state.read_text().replace("gripper:", "joint_7:") + "  gripper:\n    id: 8\n")
    for read_only, confirmation in ((True, ""), (False, "MOVE_REAL_ARM")):
        with pytest.raises(RuntimeError, match="pixi run calibrate"):
            real_launch.validate_inputs(str(tmp_path), str(state), str(limits), read_only, confirmation)


def test_real_launch_requires_existing_inputs_and_motion_confirmation(tmp_path):
    port = tmp_path / "ttyARM"
    port.touch()
    state, _, limits = _calibration(tmp_path)

    real_launch.validate_inputs(str(port), str(state), str(limits), True, "")
    with pytest.raises(RuntimeError, match="MOVE_REAL_ARM"):
        real_launch.validate_inputs(str(port), str(state), str(limits), False, "")
    real_launch.validate_inputs(str(port), str(state), str(limits), False, "MOVE_REAL_ARM")
    with pytest.raises(RuntimeError, match="does not exist"):
        real_launch.validate_inputs(str(tmp_path / "missing"), str(state), str(limits), True, "")


@pytest.mark.parametrize("filename", ["display.launch.py", "real.launch.py"])
def test_robot_description_is_evaluated_as_xml_string(filename, tmp_path, monkeypatch):
    from launch import LaunchContext
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters, normalize_parameters

    spec = importlib.util.spec_from_file_location("description_launch", PACKAGE / "launch" / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    parameters = []

    def capture_node(**kwargs):
        parameters.extend(p for p in kwargs.get("parameters", []) if isinstance(p, dict))
        return Node(**kwargs)

    monkeypatch.setattr(module, "Node", capture_node)
    state, _, limits = _calibration(tmp_path)
    context = LaunchContext()
    context.launch_configurations.update(
        use_ros2_control="false", port=str(tmp_path), joint_config_file=str(state),
        joint_limits_file=str(limits),
        read_only="true", confirm_hardware="",
    )
    if filename == "display.launch.py":
        module.generate_launch_description()
    else:
        module._launch_setup(context)
    assert parameters
    for parameter in parameters:
        value = evaluate_parameters(context, normalize_parameters([parameter]))[0]["robot_description"]
        assert isinstance(value, str)
        assert '<link name="camera_optical_frame"' in value
