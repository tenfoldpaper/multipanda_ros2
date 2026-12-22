"""Start every launch file of the real robot on mock hardware."""
import math
import re
import xml.etree.ElementTree as ElementTree

from control_msgs.msg import DynamicJointState
import pytest
from rcl_interfaces.srv import GetParameters
from robot_test import joint_names, RobotSoftware
from sensor_msgs.msg import JointState

DUAL = ['robot_ip_1:=none', 'robot_ip_2:=none']
DUAL_IDS = ['arm_id_1:=left', 'arm_id_2:=right']
NO_RVIZ = ['use_rviz:=false']
JSB = 'joint_state_broadcaster'
JOINT_1_LIMIT = {'panda': 2.8973, 'fr3': 2.9007}

LAUNCH_FILES = {
    'franka': ('franka_bringup', 'franka.launch.py', ['robot_ip:=none', *NO_RVIZ], [JSB],
               ['{robot}']),
    'dual_franka': ('franka_bringup', 'dual_franka.launch.py', [*DUAL, *DUAL_IDS, *NO_RVIZ], [JSB],
                    ['left', 'right']),
    'multimode_franka': ('franka_bringup', 'multimode_franka.launch.py',
                         ['robot_ip_1:=none', *NO_RVIZ], [JSB], ['{robot}']),
    'dual_multimode_franka': ('franka_bringup', 'dual_multimode_franka.launch.py',
                              [*DUAL, *NO_RVIZ], [JSB], ['rl_left', 'rl_right']),
    'moveit': ('franka_moveit_config', 'moveit.launch.py', ['robot_ip:=none'],
               [JSB, '{robot}_arm_controller'], ['{robot}']),
    'dual_moveit': ('franka_moveit_config', 'dual_moveit.launch.py', [*DUAL, *DUAL_IDS],
                    [JSB, 'dual_{robot}_arm_controller'], ['left', 'right']),
}

PROBLEMS = re.compile(
    r'\[controller_manager\].*deprecated'
    r'|\[controller_manager\].*(Loader for controller|Could not|Failed)(?!.*FIFO RT)'
    r'|\[(spawner|ros2_control_controller_spawner)_.*(Failed|not found)'
    r'|\[FATAL\]'
    r'|Caught exception in launch')


def joint_limits(robot):
    """Return the upper joint limits in the robot description that is in use."""
    values = robot.call(GetParameters, '/robot_state_publisher/get_parameters',
                        names=['robot_description']).values
    return {joint.get('name'): float(joint.find('limit').get('upper'))
            for joint in ElementTree.fromstring(values[0].string_value).iter('joint')
            if joint.get('type') in ('revolute', 'prismatic')}


@pytest.mark.parametrize('robot_type', ['panda', 'fr3'])
@pytest.mark.parametrize('name', LAUNCH_FILES)
def test_launch_file(name, robot_type, tmp_path):
    package, launch_file, args, controllers, arms = LAUNCH_FILES[name]
    controllers = [controller.format(robot=robot_type) for controller in controllers]
    arms = [arm.format(robot=robot_type) for arm in arms]
    with RobotSoftware(tmp_path) as robot:
        robot.start('ros2', 'launch', package, launch_file, *args, 'use_fake_hardware:=true',
                    f'robot_type:={robot_type}')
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
        limits = {name: limit for name, limit in joint_limits(robot).items() if 'finger' not in name}
        assert sorted(limits) == sorted(joint_names(*arms))
        assert {limits[f'{arm}_joint1'] for arm in arms} == {JOINT_1_LIMIT[robot_type]}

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


@pytest.mark.parametrize('robot_type', ['panda', 'fr3'])
@pytest.mark.parametrize('name, arms', [
    ('franka', ['{robot}']), ('moveit', ['{robot}']), ('dual_moveit', ['left', 'right'])])
def test_grippers(name, arms, robot_type, tmp_path):
    """Every gripper has the name of its arm and moves the fingers of this arm."""
    package, launch_file, args, _, _ = LAUNCH_FILES[name]
    arms = [arm.format(robot=robot_type) for arm in arms]
    load = ['load_gripper_1:=true', 'load_gripper_2:=true'] if 'dual' in name else [
        'load_gripper:=true']
    with RobotSoftware(tmp_path) as robot:
        robot.start('ros2', 'launch', package, launch_file, *args, *load,
                    'use_fake_hardware:=true', f'robot_type:={robot_type}')
        for arm in arms:
            message = robot.receive(JointState, f'/{arm}_gripper/joint_states', timeout=30)
            assert list(message.name) == [f'{arm}_finger_joint1', f'{arm}_finger_joint2']

        def open_fingers():
            message = robot.receive(JointState, '/joint_states')
            positions = dict(zip(message.name, message.position))
            return all(positions.get(f'{arm}_finger_joint1') == 0.035 for arm in arms)
        robot.wait_until(open_fingers, 20, 'the fingers are not in /joint_states')
