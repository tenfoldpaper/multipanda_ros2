"""Run the multi-mode controller with its real robot configurations."""
import pytest
from robot_test import check_controller, RobotSoftware

SETUPS = {
    'panda': ('panda_arm.urdf.xacro', ['robot_ip:=1'], 'single_multimode.yaml',
              'multi_mode_controller', ['panda']),
    'fr3': ('fr3_arm.urdf.xacro', ['robot_ip:=1'], 'fr3_single_multimode.yaml',
            'multi_mode_controller', ['fr3']),
    'dual': ('dual_panda_arm.urdf.xacro',
             ['robot_ip_1:=1', 'robot_ip_2:=2', 'arm_id_1:=rl_left', 'arm_id_2:=rl_right'],
             'dual_multimode.yaml', 'real_multi_mode_controller', ['rl_left', 'rl_right']),
}


@pytest.mark.parametrize('setup', SETUPS)
def test_multi_mode_controller(setup, tmp_path):
    xacro_file, xacro_args, config, controller, arms = SETUPS[setup]
    with RobotSoftware(tmp_path) as robot:
        robot.start_with_fake_robot(
            xacro_file, xacro_args, config, ['controller_manager', 'ros2_control_node'])
        # The controllets that start automatically hold the current pose
        check_controller(robot, controller, arms, 0.01)
