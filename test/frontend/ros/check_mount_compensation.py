"""Run after sourcing the isolated Humble build. No devices or TF required."""
import math
import os
import signal
import subprocess
import time
import unittest

from ament_index_python.packages import get_package_prefix
from domain_coordinator import domain_id
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import JointState


class TestMount(unittest.TestCase):
    def wait(self, predicate):
        deadline = time.monotonic() + 8
        while not predicate() and time.monotonic() < deadline:
            self.assertIsNone(self.process.poll())
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.assertTrue(predicate())

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
        self.assertEqual(self.process.wait(timeout=8), 0)

    def setUp(self):
        domain = domain_id()
        os.environ['ROS_DOMAIN_ID'] = str(domain.__enter__())
        self.addCleanup(domain.__exit__, None, None, None)
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('mount_observer')
        self.addCleanup(self.node.destroy_node)
        self.received = []
        self.odom = self.node.create_publisher(Odometry, '/odometry', 10)
        self.encoder = self.node.create_publisher(JointState, '/zlio/mount_joint', 10)
        self.node.create_subscription(Odometry, '/zlio/chassis_odometry', self.received.append, 10)
        executable = get_package_prefix('zlio') + '/lib/zlio/mount_compensation'
        self.process = subprocess.Popen([executable])
        self.addCleanup(self.stop)
        self.wait(lambda: self.odom.get_subscription_count() and self.encoder.get_subscription_count()
                  and self.node.count_publishers('/zlio/chassis_odometry'))

    def joint(self, ms, yaw):
        sample = JointState(name=['aux', 'mount_yaw'], position=[0., yaw], velocity=[0., 2.])
        sample.header.stamp.sec = 10
        sample.header.stamp.nanosec = ms * 1_000_000
        self.encoder.publish(sample)

    def send(self, ms):
        msg = Odometry(child_frame_id='base_link')
        msg.header.frame_id = 'odom'
        msg.header.stamp.sec = 10
        msg.header.stamp.nanosec = ms * 1_000_000
        msg.pose.pose.orientation.z = 1.
        msg.pose.pose.orientation.w = 0.
        msg.pose.pose.position.y = 3.
        msg.twist.twist.linear.x = -1.
        msg.twist.twist.angular.z = 2.
        self.odom.publish(msg)

    def test_bracket_and_gap(self):
        self.send(10)  # not bracketed
        self.send(50)  # midpoint across +pi/-pi
        self.send(90)  # no joint within 30 ms
        self.send(200)  # exact
        self.joint(40, math.pi - .02)
        self.joint(60, -math.pi + .02)
        self.joint(200, math.pi)
        self.wait(lambda: self.received and self.received[-1].header.stamp.nanosec == 200_000_000)
        self.assertEqual([m.header.stamp.nanosec for m in self.received], [50_000_000, 200_000_000])
        for m in self.received:
            self.assertEqual((m.header.frame_id, m.child_frame_id), ('odom', 'chassis_link'))
            self.assertAlmostEqual(m.pose.pose.position.y, 3.)
            self.assertAlmostEqual(abs(m.pose.pose.orientation.w), 1.)
            self.assertAlmostEqual(m.twist.twist.linear.x, 1.)
            self.assertAlmostEqual(m.twist.twist.angular.z, 0.)


if __name__ == '__main__':
    unittest.main()
