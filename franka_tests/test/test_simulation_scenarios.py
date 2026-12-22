"""Tests that each need a simulation of their own: external wrench, MoveIt and Garmi."""
import os
import shutil
import subprocess

from ament_index_python.packages import get_package_share_directory, get_packages_with_prefixes
from franka_msgs.msg import FrankaState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from mujoco_ros_msgs.srv import SetPause
import numpy as np
import pytest
import rclpy
from robot_test import config_path, joint_names, RobotSoftware
from simulation_test import (call_action, JSB, SERVER_ARGS, START_POSITIONS,
                             wait_for_controllers)


def test_external_wrench(tmp_path):
    """Hang a weight of 1 kg on the hand and read its force in the frames of base and hand."""
    models = os.path.join(get_package_share_directory('franka_description'), 'mujoco', 'franka')
    shutil.copytree(models, tmp_path / 'models')
    scene = tmp_path / 'models' / 'weight.xml'
    scene.write_text('''
        <mujoco>
          <include file="scene.xml"/>
          <worldbody>
            <body name="weight" pos="-0.3069 0 0.387">
              <joint type="free" damping="0.1"/>
              <geom type="sphere" size="0.02" mass="1" contype="0" conaffinity="0"/>
              <site name="hook" pos="0 0 0.1"/>
            </body>
          </worldbody>
          <equality><connect site1="hook" site2="panda_ee_site"/></equality>
        </mujoco>''')
    xacro_file = os.path.join(get_package_share_directory('franka_description'), 'robots', 'sim',
                              'panda_arm_sim.urdf.xacro')
    urdf = subprocess.run(
        ['xacro', xacro_file, 'arm_id:=panda', 'hand:=true',
         f'initial_positions:={" ".join(map(str, START_POSITIONS))}'],
        check=True, capture_output=True, text=True).stdout
    with RobotSoftware(tmp_path) as robot:
        robot.config = config_path('single_sim_controllers.yaml', 'sim')
        robot.start_robot_state_publisher(urdf)
        robot.start('ros2', 'launch', 'franka_bringup', 'launch_mujoco_ros_server.launch',
                    f'modelfile:={scene}', f'mujoco_plugin_config:={robot.config}',
                    'headless:=true', 'no_render:=true', 'unpause:=false')
        # Start paused, because the weight pulls the arm down to the floor without a controller
        robot.spawn('cartesian_impedance_controller')
        robot.spawn('franka_robot_state_broadcaster')
        client = robot.node.create_client(SetPause, '/mujoco_server/set_pause')
        assert client.wait_for_service(10)
        rclpy.spin_until_future_complete(
            robot.node, client.call_async(SetPause.Request(paused=False)), timeout_sec=10)
        robot.spin(3.0)
        state = robot.receive(FrankaState, '/franka_robot_state_broadcaster/robot_state')
        # The robot pulls the weight up. The friction of the joints must not show up in the wrench.
        assert list(state.o_f_ext_hat_k) == pytest.approx([0, 0, 9.81, 0, 0, 0], abs=0.2)
        # The same force in the frame of the hand
        hand = np.reshape(state.o_t_ee, (4, 4), order='F')
        assert list(hand[:3, :3] @ state.k_f_ext_hat_k[:3]) == pytest.approx(
            list(state.o_f_ext_hat_k[:3]), abs=0.05)
        # Joint 1 is vertical and carries nothing. Joint 2 turns about the y axis of the base.
        assert list(state.tau_ext_hat_filtered[:2]) == pytest.approx(
            [0, -9.81 * hand[0, 3]], abs=0.1)


MOVEIT = {
    'sim_moveit.launch.py': ('panda_arm_controller', 'panda_arm', ['panda']),
    'sim_dual_moveit.launch.py': (
        'dual_panda_arm_controller', 'dual_panda', ['mj_left', 'mj_right']),
}


@pytest.mark.parametrize('launch_file', MOVEIT)
def test_moveit(launch_file, tmp_path):
    """Plan and execute a motion with MoveIt."""
    controller, group, arms = MOVEIT[launch_file]
    with RobotSoftware(tmp_path, joint_state_topic='/joint_states') as robot:
        robot.start('ros2', 'launch', 'franka_moveit_config', launch_file, *SERVER_ARGS)
        wait_for_controllers(robot, [JSB, controller])
        robot.wait_until(lambda: 'You can start planning now!' in robot.log(), 30,
                         'move_group is not ready')
        target = [position + 0.3 for position in START_POSITIONS]
        goal = MoveGroup.Goal()
        goal.request.group_name = group
        goal.request.allowed_planning_time = 10.0
        goal.request.num_planning_attempts = 3
        goal.request.max_velocity_scaling_factor = 0.5
        goal.request.max_acceleration_scaling_factor = 0.5
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=joint, position=position, tolerance_above=0.001,
                            tolerance_below=0.001, weight=1.0)
            for arm in arms for joint, position in zip(joint_names(arm), target)])]
        result = call_action(robot, MoveGroup, '/move_action', goal, 60)
        assert result.error_code.val == 1, f'{result.error_code}\n{robot.log()[-6000:]}'
        robot.spin(0.5)
        positions = robot.joint_positions()
        for arm in arms:
            assert [positions[joint] for joint in joint_names(arm)] == pytest.approx(
                target, abs=0.02)


@pytest.mark.skipif('garmi_bringup' not in get_packages_with_prefixes(),
                    reason='garmi_bringup is not installed')
@pytest.mark.parametrize('package, launch_file, controllers', [
    ('garmi_bringup', 'sim_garmi.launch.py', [JSB]),
    ('garmi_moveit_config', 'sim_garmi_moveit.launch.py', [JSB, 'garmi_arm_controller']),
])
def test_garmi(package, launch_file, controllers, tmp_path):
    with RobotSoftware(tmp_path, joint_state_topic='/joint_states') as robot:
        robot.start('ros2', 'launch', package, launch_file, *SERVER_ARGS)
        wait_for_controllers(robot, controllers)
        assert set(joint_names('left', 'right')) <= set(robot.joint_positions())
