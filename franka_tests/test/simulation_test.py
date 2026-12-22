"""Helpers for the tests of the MuJoCo simulations."""
import rclpy
from rclpy.action import ActionClient

SERVER_ARGS = ['headless:=true', 'no_render:=true', 'unpause:=true']
JSB = 'joint_state_broadcaster'
START_POSITIONS = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]


def wait_for_controllers(robot, controllers):
    expected = {controller: 'active' for controller in controllers}
    robot.wait_until(lambda: robot.controller_states() == expected, 60,
                     f'the controllers {controllers} are not active')


def call_action(robot, action_type, name, goal, timeout=30):
    client = ActionClient(robot.node, action_type, name)
    assert client.wait_for_server(timeout), name
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(robot.node, future, timeout_sec=timeout)
    assert future.result() is not None and future.result().accepted, name
    future = future.result().get_result_async()
    rclpy.spin_until_future_complete(robot.node, future, timeout_sec=timeout)
    assert future.result() is not None, f'no result of {name}'
    client.destroy()
    return future.result().result
