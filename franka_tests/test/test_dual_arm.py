"""Run the driver, the broadcasters and all controllers of dual_controllers.yaml."""
from broadcaster_checks import (check_force_torque_sensor, check_force_torque_sensor_broadcaster,
                                check_standard_topics)
from franka_msgs.msg import FrankaModel
import pytest
from robot_test import check_controller, check_parameters, controllers_in, RobotSoftware

CONFIG = 'dual_controllers.yaml'
ARMS = {'left': 1, 'right': 2}


@pytest.fixture(scope='module', params=['panda', 'fr3'])
def robot(request, tmp_path_factory):
    with RobotSoftware(tmp_path_factory.mktemp('dual_arm')) as software:
        software.start_with_fake_robot(
            f'dual_{request.param}_arm.urdf.xacro',
            ['robot_ip_1:=1', 'robot_ip_2:=2', 'arm_id_1:=left', 'arm_id_2:=right',
             'hand_1:=true', 'hand_2:=true'],
            CONFIG, ['controller_manager', 'ros2_control_node'])
        yield software


def test_parameters(robot):
    check_parameters(robot, CONFIG)


@pytest.mark.parametrize('arm', ARMS)
def test_force_torque_sensor(robot, arm):
    check_force_torque_sensor(robot, arm, ARMS[arm])


@pytest.mark.parametrize('arm', ARMS)
def test_force_torque_sensor_broadcaster(robot, arm):
    check_force_torque_sensor_broadcaster(
        robot, f'{arm}_force_torque_sensor_broadcaster', ARMS[arm], f'{arm}_hand_tcp')


@pytest.mark.parametrize('arm', ARMS)
def test_standard_topics(robot, arm):
    broadcaster = f'franka_{arm}_robot_state_broadcaster'
    robot.spawn(broadcaster)
    check_standard_topics(robot, broadcaster, arm, ARMS[arm], f'{arm}_hand_tcp', 30)
    robot.unspawn(broadcaster)


@pytest.mark.parametrize('arm', ARMS)
def test_model_broadcaster(robot, arm):
    broadcaster = f'franka_{arm}_robot_model_broadcaster'
    robot.spawn(broadcaster)
    robot.receive(FrankaModel, f'/{broadcaster}/robot_model')
    robot.unspawn(broadcaster)


@pytest.mark.parametrize('controller', controllers_in(CONFIG))
def test_controller(robot, controller):
    check_controller(robot, controller, ARMS, 1.5)
