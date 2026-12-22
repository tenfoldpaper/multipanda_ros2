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
import yaml

panda_xacro_file_name = path.join(get_package_share_directory('franka_moveit_config'), 'srdf',
                                  'panda_arm.srdf.xacro')


def test_load():
    urdf = xacro.process_file(panda_xacro_file_name).toxml()
    assert urdf.find('panda_rightfinger') != -1


def test_load_without_gripper():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'hand': 'false'}).toxml()
    assert urdf.find('panda_rightfinger') == -1


def test_load_with_arm_id():
    urdf = xacro.process_file(panda_xacro_file_name,
                              mappings={'arm_id': 'totally_different_arm'}).toxml()
    assert urdf.find('totally_different_arm_joint1') != -1


@pytest.mark.parametrize('robot_type', ['panda', 'fr3'])
@pytest.mark.parametrize('srdf_file, urdf_file, settings, arms', [
    ('{}_arm', 'real/{}_arm', '{}', ['{}']),
    ('{}_arm', 'sim/{}_arm_sim', '{}', ['{}']),
    ('dual_{}', 'real/dual_{}_arm', 'dual_{}', ['left', 'right']),
    ('dual_{}', 'sim/dual_{}_arm_sim', 'sim_dual_{}', ['mj_left', 'mj_right']),
])
def test_robot_type(robot_type, srdf_file, urdf_file, settings, arms):
    """The SRDF, the joint limits and the controllers have to match the robot description."""
    arms = [arm.format(robot_type) for arm in arms]
    names = {'arm_id_1': arms[0], 'arm_id_2': arms[1]} if len(arms) == 2 else {'arm_id': arms[0]}
    hands = {'hand_1': 'true', 'hand_2': 'true'} if len(arms) == 2 else {'hand': 'true'}
    config = get_package_share_directory('franka_moveit_config')
    robots = path.join(get_package_share_directory('franka_description'), 'robots')

    def process(file_name):
        return ElementTree.fromstring(xacro.process_file(
            file_name.format(robot_type), mappings={**names, **hands}).toxml())

    def load(name):
        with open(path.join(config, 'config', f'{settings.format(robot_type)}_{name}.yaml')) as file:
            return yaml.safe_load(file)

    srdf = process(path.join(config, 'srdf', f'{srdf_file}.srdf.xacro'))
    urdf = process(path.join(robots, f'{urdf_file}.urdf.xacro'))
    limits = {joint.get('name'): joint.find('limit') for joint in urdf.iter('joint')
              if joint.get('type') in ('revolute', 'prismatic')}
    links = {link.get('name') for link in urdf.findall('link')}
    assert len(limits) == 9 * len(arms)

    groups = {group.get('name') for group in srdf.findall('group')}
    assert {f'{arm}_arm' for arm in arms} <= groups
    for state in srdf.findall('group_state'):
        assert state.get('group') in groups
        for joint in state.findall('joint'):
            limit = limits[joint.get('name')]
            assert float(limit.get('lower')) <= float(joint.get('value')) <= float(
                limit.get('upper')), f"{state.get('name')}: {joint.get('name')}"
    for pair in srdf.findall('disable_collisions'):
        assert {pair.get('link1'), pair.get('link2')} <= links

    planning = load('joint_limits')['joint_limits']
    assert set(planning) == set(limits)
    for name, limit in planning.items():
        assert limit['has_acceleration_limits']
        assert limit.get('max_velocity', 0) <= float(limits[name].get('velocity'))
    controllers = load('controllers')
    for name in controllers['controller_names']:
        assert set(controllers[name]['joints']) <= set(limits)


if __name__ == '__main__':
    pass
