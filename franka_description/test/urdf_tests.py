#  Copyright (c) 2021 Franka Emika GmbH
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

from os import path
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro

# Lower and upper position limit [rad], velocity [rad/s] and torque [Nm] of joint 1 to 7
JOINT_LIMITS = {
    'panda': [(-2.8973, 2.8973, 2.175, 87), (-1.7628, 1.7628, 2.175, 87),
              (-2.8973, 2.8973, 2.175, 87), (-3.0718, -0.0698, 2.175, 87),
              (-2.8973, 2.8973, 2.61, 12), (-0.0175, 3.7525, 2.61, 12),
              (-2.8973, 2.8973, 2.61, 12)],
    'fr3': [(-2.9007, 2.9007, 2.62, 87), (-1.8361, 1.8361, 2.62, 87),
            (-2.9007, 2.9007, 2.62, 87), (-3.0770, -0.1169, 2.62, 87),
            (-2.8763, 2.8763, 5.26, 12), (0.4398, 4.6216, 4.18, 12),
            (-3.0508, 3.0508, 5.26, 12)],
}

panda_xacro_file_name = path.join(get_package_share_directory('franka_description'), 'robots', 'real',
                                  'panda_arm.urdf.xacro')


def test_load():
    urdf = xacro.process_file(panda_xacro_file_name).toxml()
    assert urdf.find('panda_finger_joint') == -1


def test_load_with_gripper():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'hand': 'true'}).toxml()
    assert urdf.find('panda_finger_joint') != -1


def test_load_with_fake_hardware():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'use_fake_hardware': 'true'}).toxml()
    assert urdf.find('mock_components/GenericSystem') != -1


def test_load_with_robot_ip():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'robot_ip': 'franka_ip_address'}).toxml()
    assert urdf.find('franka_ip_address') != -1


def test_load_with_arm_id():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'arm_id': 'totally_different_arm'}).toxml()
    assert urdf.find('totally_different_arm_joint1') != -1


def test_check_interfaces():
    urdf = xacro.process_file(panda_xacro_file_name).toxml()
    assert urdf.find('state_interface') != -1
    assert urdf.find('command_interface') != -1
    assert urdf.find('position') != -1
    assert urdf.find('velocity') != -1
    assert urdf.find('effort') != -1


@pytest.mark.parametrize('robot_type', JOINT_LIMITS)
@pytest.mark.parametrize('file_name, arm_ids', [
    ('real/{}_arm.urdf.xacro', ['{}']),
    ('real/dual_{}_arm.urdf.xacro', ['left', 'right']),
    ('sim/{}_arm_sim.urdf.xacro', ['{}']),
    ('sim/dual_{}_arm_sim.urdf.xacro', ['left', 'right']),
])
def test_robot_type(robot_type, file_name, arm_ids):
    share = get_package_share_directory('franka_description')
    urdf = xacro.process_file(path.join(share, 'robots', file_name.format(robot_type)))
    robot = ElementTree.fromstring(urdf.toxml())
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}
    for arm_id in arm_ids:
        for i, expected in enumerate(JOINT_LIMITS[robot_type], start=1):
            limit = joints[f'{arm_id.format(robot_type)}_joint{i}'].find('limit')
            assert tuple(float(limit.get(name)) for name in (
                'lower', 'upper', 'velocity', 'effort')) == expected
    for mesh in robot.iter('mesh'):
        assert path.isfile(mesh.get('filename').replace('package://franka_description', share))


def test_mujoco_limits_of_fr3():
    model = ElementTree.parse(path.join(
        get_package_share_directory('franka_description'), 'mujoco', 'fr3', 'arm.xml'))
    joints = {joint.get('name'): joint.get('range') for joint in model.iter('joint')}
    torques = {motor.get('joint'): motor.get('ctrlrange') for motor in model.iter('motor')}
    for i, (lower, upper, _, torque) in enumerate(JOINT_LIMITS['fr3'], start=1):
        assert [float(value) for value in joints[f'joint{i}'].split()] == [lower, upper]
        assert [float(value) for value in torques[f'joint{i}'].split()] == [-torque, torque]


if __name__ == '__main__':
    pass
