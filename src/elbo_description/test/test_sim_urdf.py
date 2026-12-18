import subprocess
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from elbo_description.export_sim import sim_urdf


PACKAGE = Path(__file__).resolve().parents[1]
SIM = PACKAGE / "urdf" / "elbo.sim.urdf"


@pytest.fixture(scope="module")
def ros_urdf():
    command = ["xacro", str(PACKAGE / "urdf" / "elbo.urdf.xacro")]
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


def test_committed_file_is_current(ros_urdf):
    assert SIM.read_text() == sim_urdf(ros_urdf), 'run "pixi run export-sim" and commit the result'


def test_meshes_resolve_next_to_the_file():
    meshes = [mesh.attrib["filename"] for mesh in ET.parse(SIM).getroot().findall(".//mesh")]
    assert len(meshes) == 20
    for name in meshes:
        assert name.startswith("../meshes/")
        assert (SIM.parent / name).is_file()


def test_simulator_keeps_the_frames():
    robot = ET.parse(SIM).getroot()
    assert robot.find("mujoco/compiler").attrib == {"fusestatic": "false"}
    for link in robot.findall("link"):
        mass = link.find("inertial/mass")
        if link.attrib["name"] == "base_link":
            assert mass is None  # the fixed root
        else:
            assert float(mass.attrib["value"]) > 0
    frames = {"gripper_frame_link", "tool0", "camera_link", "camera_optical_frame"}
    assert {
        link.attrib["name"] for link in robot.findall("link")
        if link.find("inertial/mass") is not None and float(link.find("inertial/mass").attrib["value"]) == 1e-6
    } == frames


def test_sim_does_not_change_the_joints(ros_urdf):
    def joints(root):
        return [ET.tostring(joint).strip() for joint in root.findall("joint")]

    assert joints(ET.parse(SIM).getroot()) == joints(ET.fromstring(ros_urdf))
