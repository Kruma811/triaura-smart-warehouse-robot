"""TRIAURA control node.

Subscribes: /scan (LaserScan), /cmd_vel_request (Twist, manual mode)
Publishes:  /cmd_vel (Twist), /triaura/state (String)
Service:    /triaura/enable (SetBool); the robot stays still until it is enabled
"""
import signal
from dataclasses import fields

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool

from triaura_control.control_logic import Avoider, Config, limit_command, scan_to_points


class ControlNode(Node):

    def __init__(self):
        super().__init__('triaura_control')
        self.cfg = Config(**{
            f.name: float(self.declare_parameter(f.name, f.default).value)
            for f in fields(Config)})
        self.cfg.validate()
        self.mode = self.declare_parameter('mode', 'auto').value
        if self.mode not in ('auto', 'manual'):
            raise ValueError(f"mode must be 'auto' or 'manual', not '{self.mode}'")
        self.enabled = self.declare_parameter('start_enabled', False).value
        self.scan_timeout = self.declare_parameter('scan_timeout', 0.6).value
        self.request_timeout = self.declare_parameter('request_timeout', 0.6).value

        self.avoider = Avoider(self.cfg)
        self.points = []
        self.scan_time = None
        self.request = Twist()
        self.request_time = None
        self.last_state = ''

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'triaura/state', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel_request', self.on_request, 10)
        self.create_service(SetBool, 'triaura/enable', self.on_enable)
        self.create_timer(0.1, self.update)
        self.get_logger().info(
            f"Mode '{self.mode}', {'enabled' if self.enabled else 'waiting for /triaura/enable'}")

    def on_scan(self, msg):
        self.points = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                     msg.range_min, msg.range_max, self.cfg.lidar_x)
        self.scan_time = self.get_clock().now()

    def on_request(self, msg):
        self.request = msg
        self.request_time = self.get_clock().now()

    def on_enable(self, request, response):
        self.enabled = request.data
        self.avoider.reset()
        self.request_time = None
        if not self.enabled:
            self.stop()
        response.success = True
        response.message = 'enabled' if self.enabled else 'disabled'
        self.get_logger().info(f'Robot {response.message}')
        return response

    def fresh(self, stamp, timeout):
        if stamp is None:
            return False
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9 <= timeout

    def update(self):
        linear, angular = 0.0, 0.0
        if not self.enabled:
            state = 'DISABLED'
        elif not self.fresh(self.scan_time, self.scan_timeout):
            state = 'NO_SCAN'      # never drive blind
        elif self.mode == 'manual':
            state = 'MANUAL_IDLE'
            if self.fresh(self.request_time, self.request_timeout):
                state = 'MANUAL'
                linear, angular = limit_command(
                    self.points, self.request.linear.x, self.request.angular.z, self.cfg)
        else:
            linear, angular = self.avoider.step(self.points)
            state = self.avoider.state

        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=state))
        if state != self.last_state:
            self.get_logger().info(f'State: {state}')
            self.last_state = state

    def stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    # Ctrl+C or a stop request only sets a flag, so the loop ends cleanly between
    # callbacks and the final stop command is always sent
    stopping = []
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stopping.append(True))
    node = ControlNode()
    while rclpy.ok() and not stopping:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.stop()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
