"""FAST-LIO on demand: off until /fastlio/start, back off with /fastlio/stop.

  /fastlio/start   start FAST-LIO (fastlio_mapping with fastlio_config) and wait for its odometry
  /fastlio/stop    stop it like Ctrl+C, so it shuts down cleanly
  /fastlio/status  running or not, for how long, and when the last odometry came

FAST-LIO runs as a process of its own, so every start is a fresh FAST-LIO (its state lives in
global variables, a restart inside one process would have to reset them all). It publishes
camera_init -> body and /Odometry in camera_init, nothing else; no map frame here.
"""

import os
import shlex
import signal
import subprocess
import threading
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger


class Manager(Node):
    def __init__(self):
        super().__init__('fastlio_manager')
        declare = lambda name, default: self.declare_parameter(name, default).value
        self.config = declare('fastlio_config', '')       # FAST-LIO parameter file (yaml)
        self.extra_args = declare('fastlio_args', '')     # more ros args, e.g. "-p mapping.det_range:=30.0"
        self.odom_topic = declare('odom_topic', '/Odometry')
        self.start_timeout = declare('start_timeout', 60.0)  # s to wait for the first odometry
        self.stop_timeout = declare('stop_timeout', 20.0)    # s to wait after Ctrl+C, then kill

        self.process = None     # the FAST-LIO process
        self.started_at = None  # time.monotonic() of the last start
        self.odom_time = None   # time.monotonic() of the last odometry
        self.lock = threading.Lock()  # one start or stop at a time

        # Reentrant + multithreaded: start waits for odometry, which arrives in another callback.
        group = ReentrantCallbackGroup()
        self.create_subscription(Odometry, self.odom_topic, self.odom, qos_profile_sensor_data,
                                 callback_group=group)
        self.create_service(Trigger, '/fastlio/start', self.start, callback_group=group)
        self.create_service(Trigger, '/fastlio/stop', self.stop, callback_group=group)
        self.create_service(Trigger, '/fastlio/status', self.status, callback_group=group)
        if not self.config:
            self.get_logger().warn('fastlio_config is empty: FAST-LIO would start with its defaults')
        self.get_logger().info('Ready, FAST-LIO is off. Start it with /fastlio/start')

    def odom(self, msg):
        self.odom_time = time.monotonic()

    def running(self):
        return self.process is not None and self.process.poll() is None

    # --- services ---

    def start(self, request, response):
        with self.lock:
            if self.running():
                return self.reply(response, True, 'FAST-LIO is already running')
            command = ['ros2', 'run', 'fast_lio', 'fastlio_mapping', '--ros-args']
            if self.config:
                command += ['--params-file', self.config]
            command += shlex.split(self.extra_args)
            self.get_logger().info('Starting: ' + ' '.join(command))
            self.odom_time = None
            self.started_at = time.monotonic()
            # A process group of its own, so stopping it also stops the node under "ros2 run".
            self.process = subprocess.Popen(command, start_new_session=True)
            end = self.started_at + self.start_timeout
            while self.odom_time is None:
                if not self.running():
                    return self.reply(response, False,
                                      f'FAST-LIO exited with code {self.process.returncode}')
                if time.monotonic() > end:
                    self.kill()
                    return self.reply(response, False,
                                      f'No {self.odom_topic} within {self.start_timeout:g} s, stopped it '
                                      '(lidar and IMU publishing? use_sim_time right?)')
                time.sleep(0.1)
            return self.reply(response, True,
                              f'FAST-LIO started, odometry after {time.monotonic() - self.started_at:.1f} s')

    def stop(self, request, response):
        with self.lock:
            if not self.running():
                return self.reply(response, True, 'FAST-LIO is not running')
            code = self.kill()
            return self.reply(response, True, f'FAST-LIO stopped (exit code {code})')

    def status(self, request, response):
        if not self.running():
            return self.reply(response, False, 'FAST-LIO is off', log=False)
        up = time.monotonic() - self.started_at
        if self.odom_time is None:
            return self.reply(response, True, f'FAST-LIO running for {up:.0f} s, no odometry yet',
                              log=False)
        age = time.monotonic() - self.odom_time
        return self.reply(response, True,
                          f'FAST-LIO running for {up:.0f} s, last odometry {age:.1f} s ago', log=False)

    # --- helpers ---

    def kill(self):
        """Ctrl+C to FAST-LIO's process group; SIGKILL if it is still there after stop_timeout."""
        self.get_logger().info('Stopping FAST-LIO')
        os.killpg(self.process.pid, signal.SIGINT)
        try:
            return self.process.wait(timeout=self.stop_timeout)
        except subprocess.TimeoutExpired:
            self.get_logger().warn(f'FAST-LIO still running after {self.stop_timeout:g} s, killing it')
            os.killpg(self.process.pid, signal.SIGKILL)
            return self.process.wait()

    def reply(self, response, ok, message, log=True):
        response.success, response.message = ok, message
        if log:
            (self.get_logger().info if ok else self.get_logger().error)(message)
        return response


def main():
    rclpy.init()
    node = Manager()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C, or SIGTERM (docker stop)
        pass
    finally:
        if node.running():  # the container stops: FAST-LIO goes with it, cleanly
            node.kill()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
