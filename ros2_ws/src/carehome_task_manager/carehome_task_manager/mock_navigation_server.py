"""Timer-driven NavigateToPose fixture; no robot motion or environment model."""

import math
import time

from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future


class MockNavigationServer(Node):
    def __init__(self):
        super().__init__("mock_navigation_server")
        name = self.declare_parameter("navigation_action", "mock/navigate_to_pose").value
        self._duration = self.declare_parameter("duration_s", 0.3).value
        if not math.isfinite(self._duration) or self._duration <= 0:
            raise ValueError("duration_s must be positive and finite")
        self._block_first = self.declare_parameter("block_first_goal", False).value
        self._accepted_count = 0
        self._busy = False
        self._job = None
        group = ReentrantCallbackGroup()
        self._server = ActionServer(
            self, NavigateToPose, name, execute_callback=self._execute,
            goal_callback=self._goal, cancel_callback=lambda handle: CancelResponse.ACCEPT,
            callback_group=group)
        self._timer = self.create_timer(
            0.05, self._tick, callback_group=group, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _goal(self, request):
        pose = request.pose.pose
        values = (pose.position.x, pose.position.y, pose.position.z,
                  pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        if self._busy or not request.pose.header.frame_id or not all(map(math.isfinite, values)):
            return GoalResponse.REJECT
        self._busy = True
        self._accepted_count += 1
        return GoalResponse.ACCEPT

    async def _execute(self, handle):
        completion = Future()
        self._job = (handle, completion, time.monotonic(),
                     self._block_first and self._accepted_count == 1)
        self.get_logger().info("Mock NavigateToPose goal accepted (test coordinates only)")
        try:
            return await completion
        finally:
            self._job = None
            self._busy = False

    def _tick(self):
        if self._job is None:
            return
        handle, completion, started, blocked = self._job
        if completion.done():
            return
        result = NavigateToPose.Result()
        result.error_code = 0
        if handle.is_cancel_requested:
            handle.canceled()
            result.error_msg = "mock cancellation confirmed"
            completion.set_result(result)
        elif not blocked and time.monotonic() - started >= self._duration:
            handle.succeed()
            result.error_msg = "mock arrival; no physical delivery"
            completion.set_result(result)
        else:
            feedback = NavigateToPose.Feedback()
            feedback.current_pose = handle.request.pose
            feedback.distance_remaining = (1.0 if blocked else float(
                max(0, 1 - (time.monotonic() - started) / self._duration)))
            handle.publish_feedback(feedback)


def main(args=None):
    rclpy.init(args=args)
    node = MockNavigationServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
