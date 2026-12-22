"""Checks of the topics of one arm. See fake_robot/robot.hpp for the values of the fake robot."""
from ament_index_python.packages import get_packages_with_prefixes
from control_msgs.msg import DynamicJointState
from franka_msgs.msg import FrankaState
from geometry_msgs.msg import PoseStamped, TwistStamped, WrenchStamped
import pytest
from robot_test import joint_names
from sensor_msgs.msg import JointState

STANDARD_TOPICS = {
    'current_pose': PoseStamped,
    'last_desired_pose': PoseStamped,
    'desired_end_effector_twist': TwistStamped,
    'external_wrench_in_stiffness_frame': WrenchStamped,
    'external_wrench_in_base_frame': WrenchStamped,
    'measured_joint_states': JointState,
    'desired_joint_states': JointState,
    'external_joint_torques': JointState,
}


def to_list(message):
    """Return [x, y, z, rx, ry, rz] of a Twist or a Wrench."""
    first, second = (getattr(message, field) for field in message.get_fields_and_field_types())
    return [first.x, first.y, first.z, second.x, second.y, second.z]


def rotation_matrix(q):
    """Return the row-major rotation matrix of a quaternion."""
    return [1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w),
            2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2), 2 * (q.y * q.z - q.x * q.w),
            2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x**2 + q.y**2)]


def check_standard_topics(robot, broadcaster, arm, number, stiffness_frame, frequency):
    topics = {}
    for name, message_type in STANDARD_TOPICS.items():
        topics[name] = robot.receive(message_type, f'/{broadcaster}/{name}')
        assert topics[name].header.stamp.sec > 0
        expected_frame = f'{arm}_link0'
        if name == 'external_wrench_in_stiffness_frame':
            expected_frame = stiffness_frame
        assert topics[name].header.frame_id == expected_frame, name

    state = robot.receive(FrankaState, f'/{broadcaster}/robot_state')
    for name in ('current_pose', 'last_desired_pose'):
        pose = topics[name].pose
        # Known flange pose of the Panda in its start configuration
        assert [pose.position.x, pose.position.y, pose.position.z] == pytest.approx(
            [0.3069, 0.0, 0.5903], abs=1e-3)
        # o_t_ee is column-major
        assert rotation_matrix(pose.orientation) == pytest.approx(
            [state.o_t_ee[row + 4 * column] for row in range(3) for column in range(3)], abs=1e-6)

    assert to_list(topics['desired_end_effector_twist'].twist) == pytest.approx(
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert to_list(topics['external_wrench_in_stiffness_frame'].wrench) == pytest.approx(
        [number * value for value in (1, 2, 3, 0.1, 0.2, 0.3)])
    assert to_list(topics['external_wrench_in_base_frame'].wrench) == pytest.approx(
        [number * value for value in (4, 5, 6, 0.4, 0.5, 0.6)])

    for name in ('measured_joint_states', 'desired_joint_states'):
        assert topics[name].name == joint_names(arm)
        assert list(topics[name].position) == pytest.approx(list(state.q))
        assert len(topics[name].velocity) == len(topics[name].effort) == 7
    assert topics['external_joint_torques'].name == joint_names(arm)
    assert list(topics['external_joint_torques'].effort) == pytest.approx([1, 2, 3, 4, 5, 6, 7])
    assert not topics['external_joint_torques'].position

    for name, message_type in (('robot_state', FrankaState), ('current_pose', PoseStamped)):
        rate = robot.rate(message_type, f'/{broadcaster}/{name}', 3.0)
        assert rate == pytest.approx(frequency, rel=0.15), name


def check_force_torque_sensor(robot, arm, number):
    """Read the state interfaces of the sensor by means of the joint_state_broadcaster."""
    states = robot.receive(DynamicJointState, '/dynamic_joint_states')
    sensor = states.interface_values[states.joint_names.index(f'{arm}_force_torque_sensor')]
    values = dict(zip(sensor.interface_names, sensor.values))
    assert values == pytest.approx({
        'force.x': number, 'force.y': 2 * number, 'force.z': 3 * number,
        'torque.x': 0.1 * number, 'torque.y': 0.2 * number, 'torque.z': 0.3 * number})


def check_force_torque_sensor_broadcaster(robot, broadcaster, number, frame):
    if 'force_torque_sensor_broadcaster' not in get_packages_with_prefixes():
        pytest.skip('ros-jazzy-force-torque-sensor-broadcaster is not installed')
    robot.spawn(broadcaster)
    message = robot.receive(WrenchStamped, f'/{broadcaster}/wrench')
    assert message.header.frame_id == frame
    assert to_list(message.wrench) == pytest.approx(
        [number * value for value in (1, 2, 3, 0.1, 0.2, 0.3)])
    robot.unspawn(broadcaster)
