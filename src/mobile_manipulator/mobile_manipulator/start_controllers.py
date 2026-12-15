"""Bring up Gazebo controllers even when a service reply is lost."""

import time

from controller_manager_msgs.srv import (
    ConfigureController, ListControllers, LoadController, SwitchController,
)
import rclpy
from rclpy.node import Node


CONTROLLERS = ('joint_state_broadcaster', 'arm_controller', 'gripper_controller')


def next_step(states):
    """Choose one transition from the manager's current state."""
    for name in CONTROLLERS:
        state = states.get(name)
        if state is None:
            return 'load_controller', LoadController, LoadController.Request(name=name)
        if state == 'unconfigured':
            return 'configure_controller', ConfigureController, ConfigureController.Request(name=name)
        if state == 'inactive':
            req = SwitchController.Request()
            req.activate_controllers = [name]
            req.strictness = req.STRICT
            req.activate_asap = True
            req.timeout.sec = 15
            return 'switch_controller', SwitchController, req
        if state != 'active':
            raise RuntimeError(f'{name} is {state}')


def start(node):
    clients = {}
    deadline = time.monotonic() + 180

    def call(service, kind, request):
        if service not in clients:
            clients[service] = node.create_client(kind, '/controller_manager/' + service)
        client = clients[service]
        if not client.wait_for_service(timeout_sec=5):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=20)
        if not future.done():
            future.cancel()
            return None
        return future.result()

    while time.monotonic() < deadline:
        response = call('list_controllers', ListControllers, ListControllers.Request())
        if response is None:
            continue
        states = {c.name: c.state for c in response.controller}
        step = next_step(states)
        if step is None:
            node.get_logger().info('Joint state broadcaster, arm and gripper are active')
            return
        result = call(*step)
        if result is None or not result.ok:
            node.get_logger().warning(f'{step[0]} unconfirmed. Checking controller state again.')
            time.sleep(1)
    raise RuntimeError('Timed out starting controllers. Inspect ros2 control list_controllers')


def main():
    rclpy.init()
    node = Node('start_controllers')
    try:
        start(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
