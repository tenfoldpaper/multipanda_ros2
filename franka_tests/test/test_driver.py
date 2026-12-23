"""Check how the driver tells the arms apart, and what it reports for the wrong robot."""
import os
import re
import socket
import struct
import subprocess
import threading

from controller_manager_msgs.srv import SwitchController
import pytest
from robot_test import joint_names, RobotSoftware
import yaml

# The name of the first arm is part of the name of the second one
ARMS = ['fr3', 'fr3_left']
CONTROLLERS = {
    'joint_velocity': 'franka_example_controllers/JointVelocityExampleController',
    'joint_position': 'franka_example_controllers/JointPositionExampleController',
    'cartesian_velocity': 'franka_example_controllers/CartesianVelocityExampleController',
    'gravity_compensation': 'franka_example_controllers/GravityCompensationExampleController',
}


@pytest.fixture(scope='module')
def robot(tmp_path_factory):
    directory = tmp_path_factory.mktemp('driver')
    names = {f'{arm}_{name}': (arm, plugin)
             for arm in ARMS for name, plugin in CONTROLLERS.items()}
    manager = {'update_rate': 1000,
               'joint_state_broadcaster': {
                   'type': 'joint_state_broadcaster/JointStateBroadcaster'}}
    manager.update({name: {'type': plugin} for name, (_, plugin) in names.items()})
    config = {'controller_manager': {'ros__parameters': manager}}
    config.update({name: {'ros__parameters': {'arm_id': arm}} for name, (arm, _) in names.items()})
    config_file = directory / 'controllers.yaml'
    config_file.write_text(yaml.safe_dump(config))
    with RobotSoftware(directory) as software:
        software.start_with_fake_robot(
            'dual_panda_arm.urdf.xacro',
            ['robot_ip_1:=1', 'robot_ip_2:=2', *(f'arm_id_{i + 1}:={ARMS[i]}' for i in (0, 1))],
            str(config_file), ['controller_manager', 'ros2_control_node'])
        for name in names:
            software.spawn(name, '--inactive')
        yield software


def switch(robot, start=(), stop=()):
    result = robot.call(
        SwitchController, '/controller_manager/switch_controller',
        activate_controllers=list(start), deactivate_controllers=list(stop),
        strictness=SwitchController.Request.STRICT)
    assert result.ok, f'start {start}, stop {stop}\n{robot.log()[-4000:]}'


def moving_arms(robot):
    before = robot.joint_positions()
    robot.spin(1.0)
    after = robot.joint_positions()
    return [arm for arm in ARMS
            if any(abs(after[joint] - before[joint]) > 1e-4 for joint in joint_names(arm))]


@pytest.mark.parametrize('other, arm', [ARMS, ARMS[::-1]])
def test_arms_are_independent(robot, arm, other):
    """Starting and stopping one arm does not affect the other one."""
    switch(robot, start=[f'{arm}_joint_velocity'])
    assert moving_arms(robot) == [arm]
    switch(robot, start=[f'{other}_gravity_compensation'])
    assert moving_arms(robot) == [arm]
    switch(robot, stop=[f'{other}_gravity_compensation'])
    assert moving_arms(robot) == [arm]
    switch(robot, stop=[f'{arm}_joint_velocity'])
    assert moving_arms(robot) == []


@pytest.mark.parametrize('first, second', [
    ('gravity_compensation', 'joint_velocity'),
    ('joint_position', 'cartesian_velocity'),
    ('cartesian_velocity', 'cartesian_velocity'),
])
def test_switch_both_arms_at_once(robot, first, second):
    """Both arms can be switched in one step, also with different kinds of commands."""
    controllers = [f'{ARMS[0]}_{first}', f'{ARMS[1]}_{second}']
    switch(robot, start=controllers)
    states = robot.controller_states()
    assert [states[controller] for controller in controllers] == ['active', 'active']
    switch(robot, stop=controllers)


class OtherRobot:
    """Answers like a robot that needs another libfranka version. Listens on this computer only."""

    HEADER = struct.Struct('<III')  # command, command ID, size of the message

    def __init__(self):
        self.library_version = None
        self.server = socket.create_server(('127.0.0.1', 1337))
        self.server.settimeout(30)
        self.thread = threading.Thread(target=self.answer, daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.server.close()
        self.thread.join(timeout=35)

    @property
    def version(self):
        return 10 if self.library_version <= 5 else 5

    def answer(self):
        try:
            connection, _ = self.server.accept()
        except OSError:
            return
        with connection:
            request = connection.recv(self.HEADER.size + 4, socket.MSG_WAITALL)
            command, command_id, _ = self.HEADER.unpack_from(request)
            self.library_version, _ = struct.unpack_from('<HH', request, self.HEADER.size)
            incompatible = struct.pack('<BH', 1, self.version)
            size = self.HEADER.size + len(incompatible)
            connection.sendall(self.HEADER.pack(command, command_id, size) + incompatible)
            connection.recv(1)  # until the driver closes the connection


def has_realtime_kernel():
    try:
        with open('/sys/kernel/realtime') as file:
            return file.read().strip() == '1'
    except FileNotFoundError:
        return False


@pytest.mark.skipif(has_realtime_kernel(), reason='needs a computer without a real-time kernel')
def test_refuses_without_realtime_kernel(tmp_path, monkeypatch):
    """Without a real-time kernel, the driver does not even connect, unless the user allows it."""
    monkeypatch.delenv('FRANKA_ALLOW_NON_REALTIME', raising=False)
    with RobotSoftware(tmp_path) as robot, socket.create_server(('127.0.0.1', 1337)) as server:
        robot.start_driver('panda_arm.urdf.xacro', ['robot_ip:=127.0.0.1'],
                           'single_controllers.yaml', ['controller_manager', 'ros2_control_node'])
        robot.wait_until(lambda: 'Failed to initialize hardware' in robot.log(),
                         20, 'the driver did not refuse to start')
        assert 'FRANKA_ALLOW_NON_REALTIME=1' in robot.log()
        server.settimeout(1)
        with pytest.raises(socket.timeout):
            server.accept()


def test_wrong_robot(tmp_path, monkeypatch):
    """The driver of the real robot says which container is needed for the connected robot."""
    # There is no robot, so this may run on any computer
    monkeypatch.setenv('FRANKA_ALLOW_NON_REALTIME', '1')
    with RobotSoftware(tmp_path) as robot, OtherRobot() as other:
        robot.start_driver('panda_arm.urdf.xacro', ['robot_ip:=127.0.0.1'],
                           'single_controllers.yaml', ['controller_manager', 'ros2_control_node'])
        robot.wait_until(lambda: re.search(r'Use the container|unable to set realtime', robot.log()),
                         20, 'no message about the wrong robot')
        if 'unable to set realtime' in robot.log():
            pytest.skip('libfranka needs the permission for realtime threads')
        container = 'fr3' if other.version == 10 else 'panda'
        assert f'./run {container}' in robot.log()
        # Connecting must not leave threads with the priority of the control loops of the robot
        robot.spin(1.0)
        priorities = subprocess.run(
            ['ps', '-L', '-o', 'rtprio=', '-g', str(robot.processes[-1].pid)],
            stdout=subprocess.PIPE, check=True, text=True).stdout.split()
        assert priorities and '99' not in priorities
        # The packages are built against the libfranka version for the robot of this image
        if 'FRANKA_ROBOT_TYPE' in os.environ:
            versions = {'panda': 5, 'fr3': 10}
            assert other.library_version == versions[os.environ['FRANKA_ROBOT_TYPE']]
