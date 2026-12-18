import importlib.util
from pathlib import Path

from launch import LaunchDescription
import pytest
import yaml

from elbo_description import calibration as cc


PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / "config"
ARM_JOINTS = [f"joint_{index}" for index in range(1, 7)]


def _yaml(name: str):
    path = CONFIG / name
    assert path.is_file(), f"required file is missing: {path}"
    return yaml.safe_load(path.read_text())


def test_servo_uses_the_six_joint_arm_and_existing_controller():
    servo = _yaml("servo.yaml")["moveit_servo"]

    assert servo["move_group_name"] == "arm"
    assert servo["command_out_type"] == "trajectory_msgs/JointTrajectory"
    assert servo["command_out_topic"] == "/arm_controller/joint_trajectory"
    assert servo["cartesian_command_in_topic"] == "/servo_node/delta_twist_cmds"
    assert servo["joint_command_in_topic"] == "/servo_node/delta_joint_cmds"
    assert servo["incoming_command_timeout"] <= 0.1
    assert "robot_link_command_frame" not in servo
    assert "planning_frame" not in servo
    assert servo["lower_singularity_threshold"] == 80.0
    assert servo["hard_stop_singularity_threshold"] == 160.0
    assert servo["self_collision_proximity_threshold"] == 0.0001


def test_servo_launch_is_mock_only_and_keeps_gripper_separate():
    launch_path = PACKAGE / "launch" / "servo_demo.launch.py"
    assert launch_path.is_file()
    source = launch_path.read_text()

    assert "demo.launch.py" in source
    assert "moveit_servo" in source
    assert "arm_controller" in _yaml("ros2_controllers.yaml")
    assert _yaml("ros2_controllers.yaml")["gripper_controller"]["ros__parameters"]["joints"] == ["gripper"]
    assert "feetech_ros2_driver" not in source
    assert "/dev/tty" not in source
    assert "ros2 service call" not in source


@pytest.mark.parametrize("filename", ["servo_demo.launch.py", "servo_real.launch.py"])
def test_servo_uses_a_precise_ik_solver(filename):
    """Pick IK accepts any pose within 5 mm. Servo steps are about 1 mm, so with
    Pick IK every Cartesian command gives "do not move"."""
    solver = _yaml("servo_kinematics.yaml")["arm"]
    assert solver["kinematics_solver"] == "kdl_kinematics_plugin/KDLKinematicsPlugin"

    source = (PACKAGE / "launch" / filename).read_text()
    servo_parameters = source.split("ServoNode", 1)[1].split("parameters=[", 1)[1].split("]", 1)[0]
    assert "robot_description_semantic" in servo_parameters
    assert "servo_kinematics" in servo_parameters
    assert "moveit_config.robot_description_kinematics" not in servo_parameters


def test_servo_launch_module_loads():
    launch_path = PACKAGE / "launch" / "servo_demo.launch.py"
    assert launch_path.is_file()
    spec = importlib.util.spec_from_file_location("servo_demo_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert callable(module.generate_launch_description)


def test_real_servo_launch_is_guarded_and_refuses_other_arms(tmp_path):
    launch_path = PACKAGE / "launch" / "servo_real.launch.py"
    assert launch_path.is_file()
    source = launch_path.read_text()

    assert "MOVE_REAL_ARM" in source
    assert "elbo_hardware/ElboHardwareInterface" in source
    assert "real.launch.py" in source
    assert "moveit_servo::ServoNode" in source
    assert '"command_hardware": "true"' in source

    spec = importlib.util.spec_from_file_location("servo_real_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert isinstance(module.generate_launch_description(), LaunchDescription)

    record = {name: cc.calibrate(name, cc.Measurement(3000, 1200)) for name in cc.MOTOR_IDS}
    _, control, limits = cc.write_ros_files(tmp_path, "elbo", record)
    module.validate_inputs("/dev/null", str(control), str(limits), "MOVE_REAL_ARM")
    control.write_text(control.read_text().replace("gripper:", "joint_7:") + "  gripper:\n    id: 8\n")
    with pytest.raises(RuntimeError, match="pixi run calibrate"):
        module.validate_inputs("/dev/null", str(control), str(limits), "MOVE_REAL_ARM")


def test_ps4_input_launch_contains_only_input_nodes():
    launch_path = PACKAGE / "launch" / "servo_ps4_input.launch.py"
    source = launch_path.read_text()

    assert 'package="joy"' in source
    assert 'executable="joy_node"' in source
    assert 'executable="servo_joy_input"' in source
    assert "move_group" not in source
    assert "ServoNode" not in source


def test_joint_contract_remains_six_plus_one():
    controllers = _yaml("ros2_controllers.yaml")

    assert controllers["arm_controller"]["ros__parameters"]["joints"] == ARM_JOINTS
    assert controllers["arm_controller"]["ros__parameters"]["allow_nonzero_velocity_at_trajectory_end"] is True
    assert controllers["gripper_controller"]["ros__parameters"]["joints"] == ["gripper"]
