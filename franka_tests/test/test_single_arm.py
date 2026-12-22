"""Run the driver, the broadcasters and all controllers for a single Panda and FR3."""
from broadcaster_checks import (check_force_torque_sensor, check_force_torque_sensor_broadcaster,
                                check_standard_topics)
import pytest
from robot_test import check_controller, check_parameters, controllers_in, RobotSoftware

CONFIGS = {'panda': 'single_controllers.yaml', 'fr3': 'fr3_single_controllers.yaml'}
# These controllers have to keep the robot where it is. The others move it on their own.
HOLDING = ['gravity_compensation_example_controller', 'cartesian_impedance_controller',
           'joint_impedance_controller', 'joint_trajectory_controller', 'model_example_controller']


@pytest.fixture(scope='module', params=CONFIGS)
def robot(request, tmp_path_factory):
    with RobotSoftware(tmp_path_factory.mktemp('single_arm')) as software:
        software.start_with_fake_robot(
            f'{request.param}_arm.urdf.xacro', ['robot_ip:=2', 'hand:=false'],
            CONFIGS[request.param],
            ['franka_control2', 'franka_control2_node'])
        software.arm = request.param
        yield software


def test_parameters(robot):
    check_parameters(robot, CONFIGS[robot.arm])


def test_force_torque_sensor(robot):
    check_force_torque_sensor(robot, robot.arm, 2)


def test_force_torque_sensor_broadcaster(robot):
    check_force_torque_sensor_broadcaster(
        robot, 'force_torque_sensor_broadcaster', 2, f'{robot.arm}_link8')


def test_standard_topics(robot):
    robot.spawn('franka_robot_state_broadcaster')
    check_standard_topics(
        robot, 'franka_robot_state_broadcaster', robot.arm, 2, f'{robot.arm}_link8', 30)
    robot.unspawn('franka_robot_state_broadcaster')


@pytest.mark.parametrize('controller', controllers_in(CONFIGS['panda']))
def test_controller(robot, controller):
    check_controller(robot, controller, [robot.arm], 0.001 if controller in HOLDING else 1.5)


def test_same_controllers():
    assert controllers_in(CONFIGS['fr3'], True) == controllers_in(CONFIGS['panda'], True)
