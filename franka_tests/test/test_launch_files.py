"""Start every launch file of the real robot on mock hardware."""
import math
import re

from control_msgs.msg import DynamicJointState
import pytest
from robot_test import joint_names, RobotSoftware
from sensor_msgs.msg import JointState

DUAL = ['robot_ip_1:=none', 'robot_ip_2:=none']
DUAL_IDS = ['arm_id_1:=left', 'arm_id_2:=right']
NO_RVIZ = ['use_rviz:=false']
JSB = 'joint_state_broadcaster'

LAUNCH_FILES = {
    'franka': ('franka_bringup', 'franka.launch.py', ['robot_ip:=none', *NO_RVIZ], [JSB],
               ['panda']),
    'dual_franka': ('franka_bringup', 'dual_franka.launch.py', [*DUAL, *DUAL_IDS, *NO_RVIZ], [JSB],
                    ['left', 'right']),
    'multimode_franka': ('franka_bringup', 'multimode_franka.launch.py',
                         ['robot_ip_1:=none', *NO_RVIZ], [JSB], ['panda']),
    'dual_multimode_franka': ('franka_bringup', 'dual_multimode_franka.launch.py',
                              [*DUAL, *NO_RVIZ], [JSB], ['rl_left', 'rl_right']),
    'moveit': ('franka_moveit_config', 'moveit.launch.py', ['robot_ip:=none'],
               [JSB, 'panda_arm_controller'], ['panda']),
    'dual_moveit': ('franka_moveit_config', 'dual_moveit.launch.py', [*DUAL, *DUAL_IDS],
                    [JSB, 'dual_panda_arm_controller'], ['left', 'right']),
}

PROBLEMS = re.compile(
    r'\[controller_manager\].*deprecated'
    r'|\[controller_manager\].*(Loader for controller|Could not|Failed)(?!.*FIFO RT)'
    r'|\[(spawner|ros2_control_controller_spawner)_.*(Failed|not found)'
    r'|\[FATAL\]'
    r'|Caught exception in launch')


@pytest.mark.parametrize('name', LAUNCH_FILES)
def test_launch_file(name, tmp_path):
    package, launch_file, args, controllers, arms = LAUNCH_FILES[name]
    with RobotSoftware(tmp_path) as robot:
        robot.start('ros2', 'launch', package, launch_file, *args, 'use_fake_hardware:=true')
        expected = {controller: 'active' for controller in controllers}
        robot.wait_until(lambda: robot.controller_states() == expected, 60,
                         f'the controllers {controllers} are not active')

        message = robot.receive(JointState, '/franka/joint_states')
        assert sorted(message.name) == sorted(joint_names(*arms))
        assert all(math.isfinite(position) for position in message.position)
        # Nominally 1000 Hz. The limit leaves some room for a busy computer.
        assert robot.rate(JointState, '/franka/joint_states') > 500
        # joint_state_publisher adds the fingers and publishes for robot_state_publisher
        assert set(joint_names(*arms)) <= set(robot.receive(JointState, '/joint_states').name)

        states = robot.receive(DynamicJointState, '/dynamic_joint_states')
        for arm in arms:
            sensor = states.interface_values[
                states.joint_names.index(f'{arm}_force_torque_sensor')]
            assert list(sensor.values) == [0.0] * 6

        if 'moveit' in name:
            robot.wait_until(lambda: 'You can start planning now!' in robot.log(), 30,
                             'move_group is not ready')

        problems = [line for line in robot.log().splitlines() if PROBLEMS.search(line)]
        assert not problems, '\n'.join(problems)
