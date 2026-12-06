import os
import signal
import subprocess
import time
import unittest

import rclpy
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node


class DemoLaunch(unittest.TestCase):
    def test_start_and_clean_shutdown(self):
        context = Context()
        rclpy.init(context=context, domain_id=201)
        node = Node('velocity_demo_launch_test', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        received = False

        def observe(_message):
            nonlocal received
            received = True

        node.create_subscription(Odometry, '/velocity_inspector_demo/odom', observe, 10)
        process = subprocess.Popen(
            ['ros2', 'launch', 'ros2_velocity_inspector', 'demo.launch.py', 'rviz:=false'],
            env=dict(os.environ, ROS_DOMAIN_ID='201'), start_new_session=True,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            # End-to-end odometry proves all three demo nodes have started and spun.
            deadline = time.monotonic() + 8.0
            while not received and process.poll() is None and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.1)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            output, _ = process.communicate(timeout=10)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.communicate()
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
        self.assertTrue(received, output)
        self.assertEqual(process.returncode, 0, output)
        self.assertNotIn('[ERROR]', output)


if __name__ == '__main__':
    unittest.main()
