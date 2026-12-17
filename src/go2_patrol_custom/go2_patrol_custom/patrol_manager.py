#!/usr/bin/env python3
"""Waypoint patrol state machine for Unitree Go2 EDU on ROS 2 Foxy Nav2.

Sends waypoints one by one to Nav2 NavigateToPose. If a pedestrian blocks a
waypoint or the path fails, waits and retries before skipping to the next point.
"""

import math
import os
from typing import Any, Dict, List, Optional

import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String


class PatrolManager(Node):
    def __init__(self) -> None:
        super().__init__('patrol_manager')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('action_name', 'navigate_to_pose')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('startup_delay_sec', 3.0)
        self.declare_parameter('loop', True)
        self.declare_parameter('retry_count', 2)
        self.declare_parameter('retry_wait_sec', 6.0)
        self.declare_parameter('goal_timeout_sec', 60.0)
        self.declare_parameter('frame_id', 'map')

        self.waypoints: List[Dict[str, Any]] = []
        self.loop_enabled: bool = bool(self.get_parameter('loop').value)
        self.retry_count: int = int(self.get_parameter('retry_count').value)
        self.retry_wait_sec: float = float(self.get_parameter('retry_wait_sec').value)
        self.goal_timeout_sec: float = float(self.get_parameter('goal_timeout_sec').value)
        self.frame_id: str = str(self.get_parameter('frame_id').value)

        self._load_waypoints()

        action_name = str(self.get_parameter('action_name').value)
        self.action_client = ActionClient(self, NavigateToPose, action_name)
        self.status_pub = self.create_publisher(String, '/patrol/status', 10)
        self.cmd_sub = self.create_subscription(String, '/patrol/command', self._on_command, 10)

        self.state: str = 'STARTUP_WAIT' if bool(self.get_parameter('auto_start').value) else 'PAUSED'
        self.current_idx: int = 0
        self.current_retries: int = 0
        self.state_deadline: float = self._now_sec() + float(self.get_parameter('startup_delay_sec').value)
        self.goal_start_time: float = 0.0
        self.goal_handle: Any = None
        self.send_goal_future: Any = None
        self.result_future: Any = None
        self.last_published_status: str = ''

        self.timer = self.create_timer(0.5, self._tick)
        self.get_logger().info(
            'patrol_manager initialized: %d waypoints, state=%s' % (len(self.waypoints), self.state)
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _load_waypoints(self) -> None:
        path = str(self.get_parameter('waypoints_file').value)
        if not path or not os.path.isfile(path):
            self.get_logger().error('Waypoints file not found: %s' % path)
            return
        with open(path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}

        self.loop_enabled = bool(data.get('loop', self.loop_enabled))
        self.retry_count = int(data.get('retry_count', self.retry_count))
        self.retry_wait_sec = float(data.get('retry_wait_sec', self.retry_wait_sec))
        self.goal_timeout_sec = float(data.get('goal_timeout_sec', self.goal_timeout_sec))
        self.frame_id = str(data.get('frame_id', self.frame_id))
        self.waypoints = list(data.get('waypoints', []))

    def _publish_status(self, text: str) -> None:
        if text != self.last_published_status:
            self.last_published_status = text
            msg = String()
            msg.data = text
            self.status_pub.publish(msg)
            self.get_logger().info('[PATROL] %s' % text)

    def _on_command(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd in ('start', 'resume'):
            if not self.waypoints:
                self._publish_status('ERROR_NO_WAYPOINTS')
                return
            self.state = 'READY_TO_SEND'
            self._publish_status('RESUMED')
        elif cmd == 'pause':
            self._cancel_active_goal()
            self.state = 'PAUSED'
            self._publish_status('PAUSED')
        elif cmd == 'stop':
            self._cancel_active_goal()
            self.current_idx = 0
            self.current_retries = 0
            self.state = 'PAUSED'
            self._publish_status('STOPPED_AND_RESET')
        elif cmd == 'skip':
            self._cancel_active_goal()
            self._advance_waypoint()
            if self.state != 'FINISHED':
                self.state = 'READY_TO_SEND'

    def _cancel_active_goal(self) -> None:
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn('Cancel goal warning: %s' % str(exc))
        self.goal_handle = None
        self.send_goal_future = None
        self.result_future = None

    def _advance_waypoint(self) -> None:
        self.current_retries = 0
        self.current_idx += 1
        if self.current_idx >= len(self.waypoints):
            if self.loop_enabled:
                self.current_idx = 0
                self.get_logger().info('Completed full patrol loop; restarting from waypoint 0.')
            else:
                self.state = 'FINISHED'
                self._publish_status('FINISHED_ALL_WAYPOINTS')

    def _build_goal(self, wp: Dict[str, Any]) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(wp['x'])
        pose.pose.position.y = float(wp['y'])
        pose.pose.position.z = 0.0
        yaw = float(wp.get('yaw', 0.0))
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        goal.pose = pose
        return goal

    def _handle_failure(self, reason: str) -> None:
        wp = self.waypoints[self.current_idx]
        name = str(wp.get('name', 'wp_%d' % self.current_idx))
        self._cancel_active_goal()
        if self.current_retries < self.retry_count:
            self.current_retries += 1
            self.state = 'RETRY_WAIT'
            self.state_deadline = self._now_sec() + self.retry_wait_sec
            self._publish_status(
                'RETRY_WAIT:%s reason=%s attempt=%d/%d'
                % (name, reason, self.current_retries, self.retry_count)
            )
        else:
            self._publish_status('SKIP_WAYPOINT:%s reason=%s' % (name, reason))
            self._advance_waypoint()
            if self.state != 'FINISHED':
                self.state = 'READY_TO_SEND'

    def _tick(self) -> None:
        if not self.waypoints:
            self._publish_status('IDLE_NO_WAYPOINTS')
            return

        now = self._now_sec()

        if self.state in ('PAUSED', 'FINISHED'):
            return

        if self.state == 'STARTUP_WAIT':
            if now >= self.state_deadline:
                self.state = 'READY_TO_SEND'
            return

        if self.state == 'WAIT_AT_WAYPOINT':
            if now >= self.state_deadline:
                self._advance_waypoint()
                if self.state != 'FINISHED':
                    self.state = 'READY_TO_SEND'
            return

        if self.state == 'RETRY_WAIT':
            if now >= self.state_deadline:
                self.state = 'READY_TO_SEND'
            return

        if self.state == 'READY_TO_SEND':
            if not self.action_client.wait_for_server(timeout_sec=0.1):
                self._publish_status('WAITING_NAV2_SERVER')
                return
            wp = self.waypoints[self.current_idx]
            name = str(wp.get('name', 'wp_%d' % self.current_idx))
            goal_msg = self._build_goal(wp)
            self.send_goal_future = self.action_client.send_goal_async(goal_msg)
            self.goal_start_time = now
            self.state = 'WAITING_GOAL_ACCEPT'
            self._publish_status('SENDING:%s (%.2f, %.2f)' % (name, float(wp['x']), float(wp['y'])))
            return

        if self.state == 'WAITING_GOAL_ACCEPT':
            if self.send_goal_future is not None and self.send_goal_future.done():
                self.goal_handle = self.send_goal_future.result()
                self.send_goal_future = None
                if not self.goal_handle or not self.goal_handle.accepted:
                    self._handle_failure('GOAL_REJECTED')
                    return
                self.result_future = self.goal_handle.get_result_async()
                self.state = 'NAVIGATING'
                wp = self.waypoints[self.current_idx]
                name = str(wp.get('name', 'wp_%d' % self.current_idx))
                self._publish_status('NAVIGATING:%s' % name)
            elif (now - self.goal_start_time) > 10.0:
                self._handle_failure('ACCEPT_TIMEOUT')
            return

        if self.state == 'NAVIGATING':
            if (now - self.goal_start_time) > self.goal_timeout_sec:
                self._handle_failure('GOAL_TIMEOUT')
                return
            if self.result_future is not None and self.result_future.done():
                res = self.result_future.result()
                status = res.status if res is not None else GoalStatus.STATUS_UNKNOWN
                self.goal_handle = None
                self.result_future = None
                wp = self.waypoints[self.current_idx]
                name = str(wp.get('name', 'wp_%d' % self.current_idx))
                if status == GoalStatus.STATUS_SUCCEEDED:
                    wait_sec = float(wp.get('wait_sec', 2.0))
                    self.state = 'WAIT_AT_WAYPOINT'
                    self.state_deadline = now + wait_sec
                    self._publish_status('REACHED:%s wait=%.1fs' % (name, wait_sec))
                else:
                    self._handle_failure('NAV2_STATUS_%d' % int(status))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PatrolManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._cancel_active_goal()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
