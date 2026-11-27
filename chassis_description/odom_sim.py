#!/usr/bin/env python3
"""Kinematic simulator for RViz: /cmd_vel -> odom TF + wheel joint_states (no physics)."""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

R = 0.07  # wheel radius [m]
# joint name -> lateral position of wheel (ROS y, left positive) [m]
WHEELS = {
    'rear_left_wheel_joint': 0.22, 'rear_right_wheel_joint': -0.22,
    'front_left_wheel_joint': 0.175, 'front_right_wheel_joint': -0.175,
}


class OdomSim(Node):
    def __init__(self):
        super().__init__('odom_sim')
        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.pos = {n: 0.0 for n in WHEELS}
        self.last_cmd = self.get_clock().now()
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf = TransformBroadcaster(self)
        self.dt = 0.02
        self.create_timer(self.dt, self.step)

    def on_cmd(self, m):
        self.v, self.w = m.linear.x, m.angular.z
        self.last_cmd = self.get_clock().now()

    def step(self):
        now = self.get_clock().now()
        if (now - self.last_cmd).nanoseconds > 0.5e9:  # safety stop
            self.v = self.w = 0.0
        self.th += self.w * self.dt
        self.x += self.v * math.cos(self.th) * self.dt
        self.y += self.v * math.sin(self.th) * self.dt
        # forward speed of each wheel = v - w*y_wheel ; angular rate = speed / R
        for n, yw in WHEELS.items():
            self.pos[n] += (self.v - self.w * yw) / R * self.dt
        stamp = now.to_msg()

        js = JointState()
        js.header.stamp = stamp
        js.name = list(self.pos.keys())
        js.position = list(self.pos.values())
        self.js_pub.publish(js)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.th / 2)
        t.transform.rotation.w = math.cos(self.th / 2)
        self.tf.sendTransform(t)

        o = Odometry()
        o.header = t.header
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(o)


def main():
    rclpy.init()
    rclpy.spin(OdomSim())


if __name__ == '__main__':
    main()
