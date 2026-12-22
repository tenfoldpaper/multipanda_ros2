"""Run the driver, the broadcasters and all controllers of single_controllers.yaml."""
from broadcaster_checks import (check_force_torque_sensor, check_force_torque_sensor_broadcaster,
                                check_standard_topics)
import pytest
from robot_test import check_controller, check_parameters, controllers_in, RobotSoftware

CONFIG = 'single_controllers.yaml'
# These controllers have to keep the robot where it is. The others move it on their own.
HOLDING = ['gravity_compensation_example_controller', 'cartesian_impedance_controller',
           'joint_impedance_controller', 'joint_trajectory_controller', 'model_example_controller']


@pytest.fixture(scope='module')
def robot(tmp_path_factory):
    with RobotSoftware(tmp_path_factory.mktemp('single_arm')) as software:
        software.start_with_fake_robot(
            'panda_arm.urdf.xacro', ['robot_ip:=2', 'hand:=false'], CONFIG,
            ['franka_control2', 'franka_control2_node'])
        yield software


def test_parameters(robot):
    check_parameters(robot, CONFIG)


def test_force_torque_sensor(robot):
    check_force_torque_sensor(robot, 'panda', 2)


def test_force_torque_sensor_broadcaster(robot):
    check_force_torque_sensor_broadcaster(
        robot, 'force_torque_sensor_broadcaster', 2, 'panda_link8')


def test_standard_topics(robot):
    robot.spawn('franka_robot_state_broadcaster')
    check_standard_topics(robot, 'franka_robot_state_broadcaster', 'panda', 2, 'panda_link8', 30)
    robot.unspawn('franka_robot_state_broadcaster')


@pytest.mark.parametrize('controller', controllers_in(CONFIG))
def test_controller(robot, controller):
    check_controller(robot, controller, ['panda'], 0.001 if controller in HOLDING else 1.5)
