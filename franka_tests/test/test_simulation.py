"""Run the MuJoCo simulations and all controllers of their config files, without a window."""
import math
import os
import re

from franka_msgs.action import Move
from franka_msgs.msg import FrankaModel, FrankaState
from geometry_msgs.msg import PoseStamped
import numpy as np
import pytest
import rclpy
from robot_test import (check_controller, check_parameters, config_path, controllers_in,
                        joint_names, RobotSoftware)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from simulation_test import (call_action, JSB, SERVER_ARGS, START_POSITIONS,
                             wait_for_controllers)
from std_srvs.srv import Empty
from test_launch_files import PROBLEMS

SINGLE = ('franka_sim.launch.py', [JSB, 'cartesian_impedance_controller'])
DUAL = ('dual_franka_sim.launch.py', [JSB])
# robot type, launch file, controllers started by the launch file, config file, names of the arms
SIMULATIONS = {
    'panda': ('panda', *SINGLE, 'single_sim_controllers.yaml', ['panda']),
    'fr3': ('fr3', *SINGLE, 'fr3_single_sim_controllers.yaml', ['fr3']),
    'dual_panda': ('panda', *DUAL, 'dual_sim_controllers.yaml', ['mj_left', 'mj_right']),
    'dual_fr3': ('fr3', *DUAL, 'dual_sim_controllers.yaml', ['mj_left', 'mj_right']),
}


def simulation(name, directory):
    robot_type, launch_file, controllers, config, arms = SIMULATIONS[name]
    robot = RobotSoftware(directory, joint_state_topic='/joint_states')
    robot.name = name
    robot.config = config_path(config, 'sim')
    robot.arms = arms
    robot.start('ros2', 'launch', 'franka_bringup', launch_file,
                f'robot_type:={robot_type}', *SERVER_ARGS)
    return robot, controllers


@pytest.fixture(scope='module', params=SIMULATIONS)
def robot(request, tmp_path_factory):
    software, controllers = simulation(request.param, tmp_path_factory.mktemp('simulation'))
    with software:
        wait_for_controllers(software, controllers)
        positions = software.joint_positions()
        for arm in software.arms:
            assert [positions[joint] for joint in joint_names(arm)] == pytest.approx(
                START_POSITIONS, abs=0.01)
        problems = [line for line in software.log().splitlines() if PROBLEMS.search(line)]
        assert not problems, '\n'.join(problems)
        for controller in controllers:
            if controller != JSB:
                software.unspawn(controller)
        yield software
    # -2 means that it was stopped by the second of two SIGINTs, from this test and from ros2 launch
    crash = re.search(r'mujoco_node-\d+\]: process has died \[pid \d+, exit code (?!-2,).*',
                      software.log())
    assert not crash, software.log()[-6000:]


def broadcasters(robot, kind):
    """Return the names of the broadcasters of this kind and their arms."""
    names = [f'franka_{arm[3:]}_robot_{kind}_broadcaster' for arm in robot.arms]
    if len(robot.arms) == 1:
        names = [f'franka_robot_{kind}_broadcaster']
    return zip(names, robot.arms)


def test_parameters(robot):
    check_parameters(robot, os.path.basename(robot.config), 'sim')


def test_state(robot):
    for broadcaster, arm in broadcasters(robot, 'state'):
        robot.spawn(broadcaster)
        state = robot.receive(FrankaState, f'/{broadcaster}/robot_state')
        assert list(state.q) == pytest.approx(START_POSITIONS, abs=0.01)
        assert list(state.q_d) == list(state.q)
        pose = robot.receive(PoseStamped, f'/{broadcaster}/current_pose')
        assert pose.header.frame_id == f'{arm}_link0'
        # Known pose of the hand in this configuration: it points straight down, and its tool center
        # point is 0.1034 m below the flange
        assert [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z] == \
            pytest.approx([0.3069, 0.0, 0.5903 - 0.1034], abs=5e-3)
        o_t_ee = np.reshape(state.o_t_ee, (4, 4), order='F')
        assert o_t_ee[:3, :3] == pytest.approx(np.diag([1, -1, -1]), abs=0.02)
        # The hand is turned by -45 degrees about the z axis of the flange
        c = math.sqrt(0.5)
        assert np.reshape(state.f_t_ee, (4, 4), order='F') == pytest.approx(np.array(
            [[c, c, 0, 0], [-c, c, 0, 0], [0, 0, 1, 0.1034], [0, 0, 0, 1]]), abs=1e-5)
        robot.unspawn(broadcaster)


def test_jacobian(robot):
    """Compare with the known geometry of the arm, also for arms with a rotated base."""
    for broadcaster, _ in broadcasters(robot, 'model'):
        robot.spawn(broadcaster)
        jacobian = robot.receive(FrankaModel, f'/{broadcaster}/robot_model').ee_zero_jacobian
        # Joint 1 turns about the z axis of the base, so its column is (z x p, z) in the base
        # frame. The end effector is straight in front of the base, 0.1034 m below the flange.
        assert list(jacobian[:6]) == pytest.approx([0, 0.3069, 0, 0, 0, 1], abs=5e-3)
        # Joint 2 turns about the y axis of the base, 0.333 m above it: (y x p, y)
        assert list(jacobian[6:12]) == pytest.approx(
            [0.5903 - 0.1034 - 0.333, 0, -0.3069, 0, 1, 0], abs=5e-3)
        robot.unspawn(broadcaster)


def test_gripper(robot):
    for arm in robot.arms:
        for width in (0.06, 0.02):
            result = call_action(robot, Move, f'/{arm}_gripper_sim_node/move',
                                 Move.Goal(width=width, speed=0.1))
            assert result.success, result.error
            # The action finishes shortly before the fingers stop
            topic = f'/{arm}_gripper_sim_node/joint_states'
            robot.wait_until(
                lambda: list(robot.receive(JointState, topic).position) == pytest.approx(
                    [width / 2] * 2, abs=1e-3), 3, f'the fingers do not reach {width}')


@pytest.mark.parametrize('name, controller', [
    (name, controller) for name, (_, _, _, config, _) in SIMULATIONS.items()
    for controller in controllers_in(config, directory='sim')])
def test_controller(robot, name, controller):
    if name != robot.name:
        pytest.skip('belongs to another simulation')
    check_controller(robot, controller, robot.arms, 1.5)


def test_reset(robot):
    """Reset the simulation. The controller manager has to accept that the time starts again."""
    before = robot.receive(Clock, '/clock').clock.sec
    client = robot.node.create_client(Empty, '/mujoco_server/reset')
    assert client.wait_for_service(10)
    rclpy.spin_until_future_complete(robot.node, client.call_async(Empty.Request()), timeout_sec=10)
    robot.wait_until(lambda: robot.receive(Clock, '/clock').clock.sec < before, 10,
                     'the time does not start again')
    wait_for_controllers(robot, [JSB])
    robot.joint_positions()
