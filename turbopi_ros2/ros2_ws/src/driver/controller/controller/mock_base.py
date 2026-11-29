"""ROS-only base simulator; never imports a motor or serial hardware driver."""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .base_guard import BaseCommandGuard


class MockBase(Node):
    def __init__(self):
        super().__init__('mock_base_controller')
        self.guard = BaseCommandGuard()
        self.x = self.y = self.yaw = 0.0
        self.last_tick = time.monotonic()
        self.declare_parameter('simulate_disconnected', False)
        self.declare_parameter('simulate_stale_feedback', False)
        self.declare_parameter('simulate_fault', False)
        self.states = self.create_publisher(Odometry, '/odom', 1)
        self.status = self.create_publisher(String, '/base/status', 1)
        self.create_subscription(TwistStamped, '/base/cmd_vel_stamped', self.command, 1)
        self.create_service(SetBool, '/base/enable', self.enable)
        self.create_service(Trigger, '/base/stop', self.stop)
        self.create_timer(1 / 30, self.tick)
        self.last_stamp = self.get_clock().now().to_msg()

    def blocked(self):
        return self.get_parameter('simulate_disconnected').value or self.get_parameter('simulate_fault').value

    def command(self, message):
        if self.blocked():
            return
        try:
            if message.header.frame_id not in ('', 'base_link') or any(
                value != 0 for value in (message.twist.linear.z, message.twist.angular.x, message.twist.angular.y)
            ):
                raise ValueError('Invalid base frame/components')
            self.guard.command((message.twist.linear.x, message.twist.linear.y, message.twist.angular.z),
                               time.monotonic(), time.time(), message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)
        except (ValueError, TypeError) as exception:
            self.guard.stop('stopped invalid-command')
            self.get_logger().warning(str(exception))

    def enable(self, request, response):
        response.success = not (request.data and self.blocked())
        if response.success:
            self.guard.enable(request.data, time.monotonic(), time.time())
        response.message = 'Mock base enable accepted' if response.success else 'Simulated connection/fault blocks enable'
        return response

    def stop(self, request, response):
        self.guard.stop()
        response.success = True
        response.message = 'Mock base stopped; explicit enable required'
        return response

    def tick(self):
        now = time.monotonic()
        dt = min(.1, now - self.last_tick)
        self.last_tick = now
        if self.blocked():
            self.guard.stop('faulted' if self.get_parameter('simulate_fault').value else 'disconnected')
        vx, vy, wz = self.guard.tick(now, dt)
        self.x += (vx * math.cos(self.yaw) - vy * math.sin(self.yaw)) * dt
        self.y += (vx * math.sin(self.yaw) + vy * math.cos(self.yaw)) * dt
        self.yaw += wz * dt
        if self.get_parameter('simulate_disconnected').value:
            return
        self.status.publish(String(data='base mock ' + self.guard.status))
        message = Odometry()
        if not self.get_parameter('simulate_stale_feedback').value:
            self.last_stamp = self.get_clock().now().to_msg()
        message.header.stamp = self.last_stamp
        message.header.frame_id = 'odom'
        message.child_frame_id = 'base_link'
        message.pose.pose.position.x, message.pose.pose.position.y = self.x, self.y
        message.pose.pose.orientation.z = math.sin(self.yaw / 2)
        message.pose.pose.orientation.w = math.cos(self.yaw / 2)
        message.twist.twist.linear.x, message.twist.twist.linear.y = vx, vy
        message.twist.twist.angular.z = wz
        self.states.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = MockBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
