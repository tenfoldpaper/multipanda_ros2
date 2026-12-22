"""Helpers to start the robot software without a robot and to observe it."""
import contextlib
import math
import os
import re
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import (ConfigureController, ListControllers, LoadController,
                                         UnloadController)
import domain_coordinator
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import yaml

BROADCASTER_ARGS = ['--controller-ros-args', '-r joint_states:=franka/joint_states']


def config_path(name, directory='real'):
    return os.path.join(get_package_share_directory('franka_bringup'), 'config', directory, name)


def controllers_in(config, with_broadcasters=False, directory='real'):
    """Return the names of the controllers that a config file defines."""
    with open(config_path(config, directory)) as file:
        parameters = yaml.safe_load(file)['controller_manager']['ros__parameters']
    names = [name for name, value in parameters.items() if isinstance(value, dict)]
    return [name for name in names if with_broadcasters or 'broadcaster' not in name]


def controller_parameters(config, controller, directory='real'):
    """Return the parameters of a controller in a config file, e.g. {'gains.p': 1.0}."""
    def flatten(parameters, prefix=''):
        for name, value in parameters.items():
            if isinstance(value, dict):
                yield from flatten(value, f'{prefix}{name}.')
            else:
                yield prefix + name, value

    with open(config_path(config, directory)) as file:
        section = yaml.safe_load(file).get(controller, {})
    return dict(flatten(section.get('ros__parameters', {})))


def joint_names(*arms):
    return [f'{arm}_joint{i}' for arm in arms for i in range(1, 8)]


@contextlib.contextmanager
def isolated_ros():
    """Keep the tests away from every other ROS system, in particular from a running robot."""
    domains = iter(range(60, 100))
    with domain_coordinator.domain_id(lambda: next(domains)) as domain:
        os.environ.update({
            'ROS_DOMAIN_ID': str(domain),
            'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
            # RViz is part of some launch files, but must not open windows
            'QT_QPA_PLATFORM': 'offscreen',
            'DISPLAY': '',
        })
        os.environ.pop('ROS_STATIC_PEERS', None)
        rclpy.init()
        try:
            yield
        finally:
            rclpy.shutdown()


class RobotSoftware:
    """A set of running processes, with a node to observe them."""

    def __init__(self, directory, joint_state_topic='/franka/joint_states'):
        self.directory = directory
        self.joint_state_topic = joint_state_topic
        self.log_path = os.path.join(directory, 'log.txt')
        self.processes = []
        self.node = None
        self.messages = {}

    def __enter__(self):
        self.node = rclpy.create_node('robot_test')
        return self

    def __exit__(self, *_):
        for sig, timeout in ((signal.SIGINT, 8), (signal.SIGKILL, 5)):
            for process in self.processes:
                # Also reaches children whose parent has exited already
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(process.pid, sig)
            for process in self.processes:
                with contextlib.suppress(subprocess.TimeoutExpired):
                    process.wait(timeout)
        self.node.destroy_node()

    def start(self, *command):
        with open(self.log_path, 'a') as log:
            self.processes.append(subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))

    def start_with_fake_robot(self, xacro_file, xacro_args, config, executable):
        """Run the driver and configuration of the real robot, connected to a fake robot."""
        self.start_driver(xacro_file, xacro_args, config, executable, 'franka_tests/FakeRobotHardware')
        self.spawn('joint_state_broadcaster', *BROADCASTER_ARGS)

    def start_driver(self, xacro_file, xacro_args, config, executable, replacement=None):
        """Run the driver and configuration of the real robot, optionally with another plugin."""
        xacro_path = os.path.join(
            get_package_share_directory('franka_description'), 'robots', 'real', xacro_file)
        urdf = subprocess.run(['xacro', xacro_path, *xacro_args], check=True,
                              capture_output=True, text=True).stdout
        plugin = 'franka_hardware/FrankaMultiHardwareInterface'
        assert urdf.count(plugin) == 1
        urdf = urdf.replace(plugin, replacement or plugin)
        self.config = config_path(config)
        self.start_robot_state_publisher(urdf)
        self.start('ros2', 'run', *executable, '--ros-args', '--params-file', self.config)

    def start_robot_state_publisher(self, urdf):
        parameters = os.path.join(self.directory, 'robot_description.yaml')
        with open(parameters, 'w') as file:
            yaml.safe_dump({'/**': {'ros__parameters': {'robot_description': urdf}}}, file)
        self.start('ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
                   '--ros-args', '--params-file', parameters)

    def log(self):
        with open(self.log_path, errors='replace') as file:
            return re.sub(r'\x1b\[[0-9;]*m', '', file.read())

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait_until(self, condition, timeout, what):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return
            self.spin(0.1)
        raise AssertionError(f'Timeout: {what}\n{self.log()[-6000:]}')

    def controller_states(self):
        client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        try:
            if not client.wait_for_service(timeout_sec=1.0):
                return {}
            future = client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            result = future.result()
            return {c.name: c.state for c in result.controller} if result else {}
        finally:
            self.node.destroy_client(client)

    def call(self, service_type, service, **request):
        client = self.node.create_client(service_type, service)
        try:
            assert client.wait_for_service(timeout_sec=10), service
            future = client.call_async(service_type.Request(**request))
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=20)
            assert future.done(), f'{service} does not answer'
            return future.result()
        finally:
            self.node.destroy_client(client)

    def spawn(self, controller, *args):
        self._run_spawner('spawner', controller, '--param-file', self.config, *args)

    def unspawn(self, controller):
        self._run_spawner('unspawner', controller)

    def _run_spawner(self, *command):
        result = subprocess.run(['ros2', 'run', 'controller_manager', *command], timeout=60,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        assert result.returncode == 0, f'{result.stdout}\n{self.log()[-6000:]}'

    def subscribe(self, message_type, topic):
        """Collect the messages of a topic in self.messages[topic]."""
        if topic not in self.messages:
            self.messages[topic] = []
            self.node.create_subscription(
                message_type, topic, self.messages[topic].append, qos_profile_sensor_data)

    def receive(self, message_type, topic, timeout=15):
        """Return a message that is sent after this call."""
        self.subscribe(message_type, topic)
        self.messages[topic].clear()
        self.wait_until(lambda: self.messages[topic], timeout, f'no message on {topic}')
        return self.messages[topic][-1]

    def rate(self, message_type, topic, seconds=2.0):
        self.receive(message_type, topic)
        self.messages[topic].clear()
        start = time.monotonic()
        self.spin(seconds)
        return len(self.messages[topic]) / (time.monotonic() - start)

    def joint_positions(self):
        """Return the positions of the arm joints."""
        message = self.receive(JointState, self.joint_state_topic)
        return {name: position for name, position in zip(message.name, message.position)
                if 'finger' not in name}


def check_parameters(robot, config, directory='real'):
    """
    Load all controllers without passing a parameter file, like rqt_controller_manager does.

    They have to get the parameters of the config file nevertheless.
    """
    manager = '/controller_manager'
    loaded = [c.name for c in robot.call(ListControllers, f'{manager}/list_controllers').controller]
    for controller in controllers_in(config, with_broadcasters=True, directory=directory):
        if controller in loaded:
            continue  # started by the launch file
        assert robot.call(LoadController, f'{manager}/load_controller', name=controller).ok
        expected = controller_parameters(config, controller, directory)
        values = robot.call(GetParameters, f'/{controller}/get_parameters', names=list(expected))
        for (name, value), actual in zip(expected.items(), values.values):
            assert parameter_value_to_python(actual) == pytest.approx(value), \
                f'{name} of {controller}'
        assert robot.call(ConfigureController, f'{manager}/configure_controller',
                          name=controller).ok, f'{controller}\n{robot.log()[-3000:]}'
        assert robot.call(UnloadController, f'{manager}/unload_controller', name=controller).ok


def check_controller(robot, controller, arms, max_motion):
    """Load, run and unload a controller. Return how far the joints moved."""
    log_length = len(robot.log())
    before = robot.joint_positions()
    assert sorted(before) == sorted(joint_names(*arms))
    robot.spawn(controller)
    motion = 0.0
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        positions = robot.joint_positions()
        assert all(math.isfinite(position) for position in positions.values())
        motion = max(motion, *(abs(positions[joint] - before[joint]) for joint in before))
    assert robot.controller_states()[controller] == 'active', robot.log()[-6000:]
    robot.unspawn(controller)
    assert motion < max_motion, f'the joints moved by {motion} rad'
    errors = [line for line in robot.log()[log_length:].splitlines()
              if re.search(r'\[(ERROR|FATAL)\]|terminate called', line)]
    assert not errors, '\n'.join(errors)
    return motion
