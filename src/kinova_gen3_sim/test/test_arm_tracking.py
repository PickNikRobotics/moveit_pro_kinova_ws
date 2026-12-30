#!/usr/bin/env python3

# Copyright 2026 PickNik Inc.
# All rights reserved.
#
# Unauthorized copying of this code base via any medium is strictly prohibited.
# Proprietary and confidential.

"""Tests that the simulated arm follows trajectories within JTAC's path tolerance.

JTAC aborts a trajectory when any joint's measured position strays from the
command by more than default_path_tolerance, and the arm's MuJoCo position
actuators lag a moving command in proportion to the joint's speed. These tests
replay moves out of the Home waypoint and back at the joint limits' full speed
and acceleration: each joint alone, then all seven together, 0.8 rad toward
zero, which keeps every joint inside its URDF limits (the tightest is 2.09 rad)
and is long enough to reach full speed. They send the command as MujocoSystem
does and fail when the lag reaches the tolerance the shared controller
configuration sets. They also run with the physics clock at 0.75 of the command
clock, for a simulation that falls behind real time.
"""

from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

MUJOCO_DIR = Path(__file__).resolve().parents[1] / "description" / "mujoco"
# The 2F-85 adds mass at the wrist, and dampratio derives each actuator's damping
# from the compiled inertia, so the gripper scene gets its own replay.
SCENES = ["scene.xml", "scene_robotiq_2f_85.xml"]
ARM_JOINTS = [f"joint_{index}" for index in range(1, 8)]
MOVE_DISTANCE = 0.8
SETTLE_TIME = 0.5
GOAL_TOLERANCE = 0.01

# The arm's collision meshes are package:// URIs into kortex_description, which
# MuJoCo resolves only with MoveIt Pro's resource provider plugin loaded.
mujoco.mj_loadAllPluginLibraries(
    str(Path(get_package_prefix("mujoco_package_uri")) / "bin" / "mujoco_plugin")
)

MOCK_SHARE = Path(get_package_share_directory("kinova_gen3_mock"))
JOINT_LIMITS = yaml.safe_load(
    (MOCK_SHARE / "config/moveit/joint_limits.yaml").read_text()
)["joint_limits"]
PATH_TOLERANCE = yaml.safe_load(
    (MOCK_SHARE / "config/control/picknik_kinova_gen3.ros2_control.yaml").read_text()
)["joint_trajectory_admittance_controller"]["ros__parameters"]["default_path_tolerance"]


def _home() -> np.ndarray:
    """Arm positions of the Home waypoint."""
    waypoints = yaml.safe_load((MOCK_SHARE / "waypoints/waypoints.yaml").read_text())
    home = next(item["joint_state"] for item in waypoints if item["name"] == "Home")
    positions = dict(zip(home["name"], home["position"]))
    return np.array([positions[name] for name in ARM_JOINTS])


def _moves(home: np.ndarray) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Moves out of Home and back: each joint alone, then all seven together."""
    toward_zero = np.where(home > 0, -1.0, 1.0) * MOVE_DISTANCE
    targets = {
        name: home + toward_zero * (np.arange(7) == index)
        for index, name in enumerate(ARM_JOINTS)
    }
    targets["all_joints"] = home + toward_zero
    moves = {}
    for name, target in targets.items():
        moves[f"Home->{name}"] = (home, target)
        moves[f"{name}->Home"] = (target, home)
    return moves


def _trapezoid(start: np.ndarray, target: np.ndarray):
    """A synchronized trapezoidal move at the joint limits' velocity and acceleration."""
    distance = target - start
    moving = [index for index, delta in enumerate(distance) if abs(delta) > 1e-6]
    speed = min(
        JOINT_LIMITS[ARM_JOINTS[i]]["max_velocity"] / abs(distance[i]) for i in moving
    )
    acceleration = min(
        JOINT_LIMITS[ARM_JOINTS[i]]["max_acceleration"] / abs(distance[i])
        for i in moving
    )
    ramp = min(speed / acceleration, np.sqrt(1.0 / acceleration))
    speed = ramp * acceleration
    cruise = max(0.0, (1.0 - acceleration * ramp**2) / speed)
    duration = 2 * ramp + cruise

    def reference(time: float) -> np.ndarray:
        if time < ramp:
            progress = 0.5 * acceleration * time**2
        elif time < ramp + cruise:
            progress = 0.5 * acceleration * ramp**2 + speed * (time - ramp)
        elif time < duration:
            progress = 1.0 - 0.5 * acceleration * (duration - time) ** 2
        else:
            progress = 1.0
        return start + progress * distance

    return duration, reference


MODELS = {
    scene: mujoco.MjModel.from_xml_path(str(MUJOCO_DIR / scene)) for scene in SCENES
}
MOVES = _moves(_home())


def test_tolerance_and_moves_were_found() -> None:
    """Guard against the replay silently testing nothing."""
    assert PATH_TOLERANCE > 0
    assert len(MOVES) == 16, sorted(MOVES)


@pytest.mark.parametrize("real_time_factor", [1.0, 0.75])
@pytest.mark.parametrize("move", sorted(MOVES))
@pytest.mark.parametrize("scene", SCENES)
def test_move_tracks_within_path_tolerance(
    scene: str, move: str, real_time_factor: float
) -> None:
    model = MODELS[scene]
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("default").id)
    addresses = [model.jnt_qposadr[model.joint(name).id] for name in ARM_JOINTS]
    actuators = [model.actuator(name).id for name in ARM_JOINTS]
    start, target = MOVES[move]
    for pose in (target, start):
        data.qpos[addresses] = pose
        mujoco.mj_forward(model, data)
        assert (
            data.ncon == 0
        ), f"{move} starts or ends in contact in {scene}, so it would not test tracking"
    data.ctrl[actuators] = start
    duration, reference = _trapezoid(start, target)

    peak_error = np.zeros(len(ARM_JOINTS))
    while data.time / real_time_factor < duration:
        command = reference(data.time / real_time_factor)
        data.ctrl[actuators] = command
        mujoco.mj_step(model, data)
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
        peak_error = np.maximum(peak_error, np.abs(command - data.qpos[addresses]))
    settle_end = data.time + SETTLE_TIME
    while data.time < settle_end:
        data.ctrl[actuators] = target
        mujoco.mj_step(model, data)

    assert peak_error.max() < PATH_TOLERANCE, dict(zip(ARM_JOINTS, peak_error.round(4)))
    goal_error = np.abs(target - data.qpos[addresses])
    assert goal_error.max() < GOAL_TOLERANCE, dict(zip(ARM_JOINTS, goal_error.round(4)))
