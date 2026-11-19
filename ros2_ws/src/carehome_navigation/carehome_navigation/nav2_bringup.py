"""Start Nav2's lifecycle nodes only once every one of them is responsive.

Nav2's lifecycle manager gives each node about 2 s to answer get_state and, if
one does not, aborts the whole bringup with no retry. In the busy simulation
container that happened repeatedly to bt_navigator (still loading its behaviour
tree plugins), leaving Nav2 inactive for the rest of the run.

This helper replaces autostart: it waits until every managed node answers
get_state, then asks the lifecycle manager to STARTUP. If that fails it RESETs
and tries again, a bounded number of times, then exits.
"""
import sys
import time

import rclpy
import yaml
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.node import Node


def managed_nodes(params_file, manager):
    with open(params_file) as stream:
        params = yaml.safe_load(stream)
    names = params[manager]['ros__parameters']['node_names']
    if not names:
        raise ValueError('no node_names for %s in %s' % (manager, params_file))
    return list(names)


class Nav2Bringup(Node):
    def __init__(self):
        super().__init__('nav2_bringup')
        self.manager = self.declare_parameter('manager', 'lifecycle_manager_navigation').value
        self.params_file = self.declare_parameter('params_file', '').value
        self.attempts = int(self.declare_parameter('attempts', 3).value)
        self.ready_timeout = float(self.declare_parameter('ready_timeout_s', 180.0).value)
        self.nodes = managed_nodes(self.params_file, self.manager)
        self.manage = self.create_client(ManageLifecycleNodes, '%s/manage_nodes' % self.manager)

    def call(self, client, request, timeout):
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.result() if future.done() else None

    def wait_responsive(self):
        """Every managed node must answer get_state (each call may take up to 10 s)."""
        deadline = time.monotonic() + self.ready_timeout
        pending = list(self.nodes)
        while pending:
            if time.monotonic() > deadline:
                raise TimeoutError('nodes not responsive: %s' % ', '.join(pending))
            name = pending[0]
            client = self.create_client(GetState, '%s/get_state' % name)
            answered = client.wait_for_service(timeout_sec=2.0) and self.call(
                client, GetState.Request(), 10.0) is not None
            self.destroy_client(client)
            if answered:
                pending.pop(0)
            else:
                self.get_logger().info('waiting for %s to answer get_state' % name)

    def command(self, value, timeout):
        if not self.manage.wait_for_service(timeout_sec=30.0):
            raise TimeoutError('%s/manage_nodes not available' % self.manager)
        request = ManageLifecycleNodes.Request()
        request.command = value
        response = self.call(self.manage, request, timeout)
        return bool(response and response.success)

    def run(self):
        for attempt in range(1, self.attempts + 1):
            self.wait_responsive()
            self.get_logger().info('all %d Nav2 nodes responsive; startup attempt %d'
                                   % (len(self.nodes), attempt))
            if self.command(ManageLifecycleNodes.Request.STARTUP, 120.0):
                self.get_logger().info('Nav2 is active')
                return True
            self.get_logger().warn('Nav2 startup failed; resetting before retrying')
            self.command(ManageLifecycleNodes.Request.RESET, 60.0)
            time.sleep(2.0)
        self.get_logger().error('Nav2 did not start after %d attempts' % self.attempts)
        return False


def main(args=None):
    rclpy.init(args=args)
    node = Nav2Bringup()
    try:
        ok = node.run()
    except TimeoutError as error:
        node.get_logger().error(str(error))
        ok = False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
