import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import tf2_ros

from npu_tracker.follow_goal_logic import (
    FollowGoalConfig,
    GoalReplacer,
    project_target,
)
from npu_tracker.shutdown import spin_until_sigint


IDLE = 'IDLE'
SENDING = 'SENDING'
ACTIVE = 'ACTIVE'
CANCELING = 'CANCELING'


class PublishFollowGoalNode(Node):

    def __init__(self, **kwargs):
        super().__init__('publish_follow_goal', **kwargs)

        # Simulation-only workspace: default to sim time so bare `ros2 run`
        # matches the launch-file behavior (README interface convention).
        # rclpy's TimeSource already declared use_sim_time (default False);
        # an explicit override (launch file, tests) always wins.
        if 'use_sim_time' not in getattr(self, '_parameter_overrides', {}):
            self.set_parameters(
                [Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.declare_parameter('follow_distance', 1.5)
        self.declare_parameter('target_update_distance', 0.3)
        self.declare_parameter('goal_update_interval_sec', 2.0)
        self.declare_parameter('goal_retry_delay_sec', 2.0)
        self.declare_parameter('pose_timeout_sec', 1.0)
        self.declare_parameter('tf_timeout_sec', 1.0)
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('base_frame', 'npu_robot/base_link')

        config = FollowGoalConfig(
            follow_distance=self.get_parameter('follow_distance').value,
            target_update_distance=self.get_parameter('target_update_distance').value,
            goal_update_interval_sec=self.get_parameter('goal_update_interval_sec').value,
            goal_retry_delay_sec=self.get_parameter('goal_retry_delay_sec').value,
        )
        self._replacer = GoalReplacer(config)
        self._follow_distance = config.follow_distance
        self._pose_timeout = self.get_parameter('pose_timeout_sec').value
        self._tf_timeout = self.get_parameter('tf_timeout_sec').value
        self._world_frame = self.get_parameter('world_frame').value
        self._base_frame = self.get_parameter('base_frame').value

        self._last_pose = None
        self._last_pose_wall = None
        self._robot_xy = None
        self._tf_error = ''
        self._phase = IDLE
        self._goal_handle = None
        self._result_pending = None
        self._pending_target = None
        self._canceling_handles = set()
        self._last_result = 'none'

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        self._goal_pose_pub = self.create_publisher(
            PoseStamped, '/npu/robot/goal_pose', 10)
        self._diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)

        self.create_subscription(PoseStamped, '/npu/drone/pose', self._on_pose, 10)

        self.create_timer(0.1, self._tick)
        self.create_timer(1.0, self._publish_diagnostics)

        self.get_logger().info('publish_follow_goal started')

    def _wall_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_pose(self, msg: PoseStamped) -> None:
        if msg.header.frame_id != self._world_frame:
            self.get_logger().warn(
                f'ignoring pose in frame {msg.header.frame_id!r}, '
                f'expected {self._world_frame!r}')
            return
        self._last_pose = msg
        self._last_pose_wall = self._wall_now()

    def _fresh_drone_xy(self):
        if self._last_pose is None or self._last_pose_wall is None:
            return None
        if self._wall_now() - self._last_pose_wall > self._pose_timeout:
            return None
        return (self._last_pose.pose.position.x, self._last_pose.pose.position.y)

    def _update_robot_xy(self) -> None:
        self._robot_xy = None
        try:
            transform = self._tf_buffer.lookup_transform(
                self._world_frame, self._base_frame, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            self._tf_error = f'robot TF unavailable: {exc}'
            return
        stamp = Time.from_msg(transform.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        if age > self._tf_timeout:
            self._tf_error = f'robot TF stale ({age:.1f}s old)'
            return
        self._tf_error = ''
        self._robot_xy = (
            transform.transform.translation.x,
            transform.transform.translation.y,
        )

    def _tick(self) -> None:
        if self._phase in (ACTIVE, CANCELING):
            self._request_result(self._goal_handle)
        drone_xy = self._fresh_drone_xy()
        self._update_robot_xy()
        if drone_xy is None or self._robot_xy is None:
            if self._phase == ACTIVE:
                self.get_logger().warn(
                    'cancelling active goal: drone pose or robot pose unavailable')
            self._cancel_active_goal()
            return
        if self._phase in (SENDING, CANCELING):
            return
        if not self._action_client.server_is_ready():
            return

        target = project_target(drone_xy, self._robot_xy, self._follow_distance)
        approved = self._replacer.update(target, self._wall_now())
        if approved is None:
            return

        if self._phase == ACTIVE:
            self._pending_target = approved
            self._cancel_active_goal()
        elif self._phase == IDLE:
            self._send_goal(approved)

    def _cancel_active_goal(self) -> None:
        goal_handle = self._goal_handle
        if self._phase != ACTIVE or goal_handle is None:
            return
        self._phase = CANCELING
        # 取消期间保留原句柄，result 到达前不能让新 goal 接管。
        goal_id = bytes(goal_handle.goal_id.uuid)
        self._canceling_handles.add(goal_id)
        try:
            goal_handle.cancel_goal_async().add_done_callback(
                lambda future, gh=goal_handle: self._on_cancel_done(future, gh))
        except Exception as exc:
            self._cancel_failed(goal_handle, f'cancel request failed: {exc}')

    def _cancel_failed(self, goal_handle, message: str) -> None:
        if self._goal_handle is not goal_handle:
            return
        self._phase = ACTIVE
        self._pending_target = None
        self._canceling_handles.discard(bytes(goal_handle.goal_id.uuid))
        self._replacer.on_rejected_or_failed(self._wall_now())
        self.get_logger().warn(message)

    def _send_goal(self, target) -> None:
        self._phase = SENDING
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._world_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = target[0]
        goal.pose.pose.position.y = target[1]
        goal.pose.pose.orientation.z = math.sin(target[2] / 2.0)
        goal.pose.pose.orientation.w = math.cos(target[2] / 2.0)

        self._goal_pose_pub.publish(goal.pose)
        self._replacer.on_sent(target, self._wall_now())
        self.get_logger().info(
            f'submitting NavigateToPose goal ({target[0]:.2f}, {target[1]:.2f})')
        try:
            self._action_client.send_goal_async(goal).add_done_callback(
                self._on_goal_response)
        except Exception as exc:
            self._phase = IDLE
            self._last_result = 'send failed'
            self._replacer.on_rejected_or_failed(self._wall_now())
            self.get_logger().warn(f'goal request failed: {exc}')

    def _on_cancel_done(self, future, goal_handle) -> None:
        if self._goal_handle is not goal_handle or self._phase != CANCELING:
            return
        try:
            response = future.result()
        except Exception as exc:
            self._cancel_failed(goal_handle, f'cancel request failed: {exc}')
            return
        if response is None:
            self._cancel_failed(goal_handle, 'cancel request failed: no response')
            return
        accepted = any(bytes(info.goal_id.uuid) == bytes(goal_handle.goal_id.uuid)
                       for info in response.goals_canceling)
        if not accepted:
            self._cancel_failed(
                goal_handle,
                f'cancel rejected (return_code {response.return_code}), '
                'backing off before retrying')
            return
        # 取消接受不等于旧 goal 已结束，替换必须等待它的 result。
        return

    def _request_result(self, goal_handle) -> None:
        # 结果请求可以重试，但结果未知时始终保留活动句柄。
        if (goal_handle is None or self._goal_handle is not goal_handle
                or self._result_pending is goal_handle
                or self._replacer.in_backoff(self._wall_now())):
            return
        try:
            future = goal_handle.get_result_async()
            self._result_pending = goal_handle
            future.add_done_callback(
                lambda result_future, gh=goal_handle: self._on_result(result_future, gh))
        except Exception as exc:
            self._result_pending = None
            self._last_result = 'result request failed'
            self._replacer.on_rejected_or_failed(self._wall_now())
            self.get_logger().warn(f'result request failed: {exc}')

    def _on_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._phase = IDLE
            self._last_result = 'goal response failed'
            self._replacer.on_rejected_or_failed(self._wall_now())
            self.get_logger().warn(f'goal response failed: {exc}')
            return
        if goal_handle is None or not goal_handle.accepted:
            self._phase = IDLE
            self._last_result = 'rejected'
            self.get_logger().warn('NavigateToPose goal rejected')
            self._replacer.on_rejected_or_failed(self._wall_now())
            return
        self._goal_handle = goal_handle
        self._phase = ACTIVE
        self._request_result(goal_handle)

    def _on_result(self, future, goal_handle) -> None:
        if self._goal_handle is not goal_handle:
            return
        self._result_pending = None
        goal_id = bytes(goal_handle.goal_id.uuid)
        replaced = goal_id in self._canceling_handles
        pending = self._pending_target if self._phase == CANCELING else None
        try:
            status = future.result().status
        except Exception as exc:
            self._last_result = 'result failed'
            self._replacer.on_rejected_or_failed(self._wall_now())
            self.get_logger().warn(f'NavigateToPose result failed: {exc}')
            return
        # 原 goal 的 result 才释放句柄，之后才能提交待替换目标。
        self._goal_handle = None
        self._pending_target = None
        self._phase = IDLE
        self._canceling_handles.discard(goal_id)
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._last_result = 'succeeded'
        elif replaced:
            self._last_result = 'replaced' if pending is not None else 'cancelled (input stale)'
        else:
            self._last_result = f'failed (status {status})'
            self.get_logger().warn(
                f'NavigateToPose goal ended with status {status}')
            self._replacer.on_rejected_or_failed(self._wall_now())
        if pending is None:
            if replaced:
                self._replacer.on_rejected_or_failed(self._wall_now())
            return
        if status != GoalStatus.STATUS_SUCCEEDED and not replaced:
            return
        if self._fresh_drone_xy() is None or self._robot_xy is None:
            self.get_logger().warn('poses went stale during cancel, dropping pending goal')
            self._replacer.on_rejected_or_failed(self._wall_now())
            return
        self._send_goal(pending)

    def _publish_diagnostics(self) -> None:
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()

        status = DiagnosticStatus()
        status.name = 'publish_follow_goal/goal'
        status.hardware_id = 'npu_robot'
        now = self._wall_now()
        if self._fresh_drone_xy() is None:
            status.level = DiagnosticStatus.WARN
            status.message = 'drone pose missing or stale'
        elif self._tf_error:
            status.level = DiagnosticStatus.WARN
            status.message = self._tf_error
        elif not self._action_client.server_is_ready():
            status.level = DiagnosticStatus.WARN
            status.message = 'waiting for NavigateToPose action server'
        elif self._replacer.in_backoff(now):
            status.level = DiagnosticStatus.WARN
            status.message = f'retry backoff after {self._last_result}'
        else:
            status.level = DiagnosticStatus.OK
            status.message = f'tracking (last result: {self._last_result})'
        array.status.append(status)
        self._diag_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = PublishFollowGoalNode()
    try:
        spin_until_sigint(node)
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
