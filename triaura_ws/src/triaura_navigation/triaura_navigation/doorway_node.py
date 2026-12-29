"""TRIAURA doorway node: find a doorway with the LiDAR and drive through it once.

Subscribes: /scan, /odom, /triaura/state
Publishes:  /cmd_vel_request (Twist, to the control node in manual mode),
            /doorway/pose (PoseStamped), /doorway/state (String), /doorway/marker (Marker)

It starts when the control node is enabled. Disable and enable again for another crossing.
"""
import math
from collections import deque
from dataclasses import fields

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from triaura_control.control_logic import Config, scan_to_points
from triaura_navigation.doorway_logic import DoorConfig, DoorwayCrosser, find_doors, to_world


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class DoorwayNode(Node):

    def __init__(self):
        super().__init__('triaura_doorway')
        self.cfg = DoorConfig(**{
            f.name: type(f.default)(self.declare_parameter(f.name, f.default).value)
            for f in fields(DoorConfig)})
        self.robot = Config()
        self.crosser = DoorwayCrosser(self.cfg, self.robot)
        self.poses = deque(maxlen=60)      # recent (time, pose), to match scans to poses
        self.points = None
        self.scan_time = -math.inf
        self.active = False
        self.last_state = ''

        self.request_pub = self.create_publisher(Twist, 'cmd_vel_request', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'doorway/pose', 10)
        self.state_pub = self.create_publisher(String, 'doorway/state', 10)
        self.marker_pub = self.create_publisher(Marker, 'doorway/marker', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(String, 'triaura/state', self.on_control_state, 10)
        self.create_timer(0.1, self.update)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.poses.append((seconds(msg.header.stamp), (p.x, p.y, yaw)))

    def on_control_state(self, msg):
        active = msg.data != 'DISABLED'
        if active != self.active:
            self.crosser.reset()
        self.active = active

    def on_scan(self, msg):
        if not self.poses:
            return
        self.points = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                     msg.range_min, msg.range_max, self.robot.lidar_x)
        self.scan_time = self.now()
        if not self.active:
            return
        stamp = seconds(msg.header.stamp)
        time, pose = min(self.poses, key=lambda item: abs(item[0] - stamp))
        if abs(time - stamp) > 0.1:
            return                         # no pose close enough to place this scan
        doors = [to_world(d, pose, self.robot.lidar_x) for d in find_doors(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max, self.cfg)]
        self.crosser.observe(doors, pose, self.now())

    def update(self):
        state = 'WAITING'
        # Without fresh data nothing is requested, and the control node stops the robot
        if self.active and self.poses and self.now() - self.scan_time < 0.6:
            linear, angular = self.crosser.step(self.points, self.poses[-1][1], self.now())
            request = Twist()
            request.linear.x = float(linear)
            request.angular.z = float(angular)
            self.request_pub.publish(request)
            state = self.crosser.state
            self.publish_door()
        self.state_pub.publish(String(data=state))
        if state != self.last_state:
            door = self.crosser.door
            where = '' if door is None else (
                f', door at ({door.x:.2f}, {door.y:.2f}), {door.width:.2f} m wide')
            self.get_logger().info(f'State: {state}{where}')
            self.last_state = state

    def publish_door(self):
        door = self.crosser.door
        if door is None or self.crosser.seen < self.cfg.confirmations:
            return
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = door.x
        pose.pose.position.y = door.y
        pose.pose.orientation.z = math.sin(door.yaw / 2)
        pose.pose.orientation.w = math.cos(door.yaw / 2)
        self.pose_pub.publish(pose)
        marker = Marker()
        marker.header = pose.header
        marker.ns = 'doorway'
        marker.type = Marker.CUBE
        marker.pose = pose.pose
        marker.scale.x, marker.scale.y, marker.scale.z = 0.05, door.width, 0.02
        marker.color.g = marker.color.a = 1.0
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = DoorwayNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
