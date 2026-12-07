"""FAST-LIO on demand: off until /fastlio/start, back off with /fastlio/stop.

  /fastlio/start   start FAST-LIO (fastlio_mapping with fastlio_config) and wait for its odometry;
                   with record_map, first a recording of /Laser_map to maps_dir/fastlio_bags/<time>
  /fastlio/stop    stop it like Ctrl+C, so it shuts down cleanly, then the recording
  /fastlio/status  running or not, for how long, when the last odometry came, where it records
  /fastlio/save_map  the last recording to one .pcd next to it (<folder>.pcd), with bag_to_map;
                   during a run: the map so far (the last seconds may still be in the recorder's cache)

FAST-LIO runs as a process of its own, so every start is a fresh FAST-LIO (its state lives in
global variables, a restart inside one process would have to reset them all). It publishes
camera_init -> body and /Odometry in camera_init, nothing else; no map frame here.

record_map: ros2 bag records /Laser_map, /tf and /tf_static (bag_cache bytes held before writing, a
new file every bag_split s). Only the recording: what /Laser_map carries is FAST-LIO's own setting
(fastlio_config). With publish.map_incremental (our config) each message holds only the points added
since the last one and FAST-LIO keeps no map in RAM, so the recording is the map: ros2 run
fastlio_manager bag_to_map <folder> -o map.pcd. If FAST-LIO stops by itself, the recording is
stopped too.
"""

from datetime import datetime
import os
from pathlib import Path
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
        self.record_map = declare('record_map', True)        # record /Laser_map /tf /tf_static to a bag
        self.maps_dir = declare('maps_dir', '/maps')         # recordings go to <maps_dir>/fastlio_bags
        self.bag_cache = declare('bag_cache', 1000000)       # bytes held in RAM before writing
        self.bag_split = declare('bag_split', 60)            # s, a new file this often

        self.process = None     # the FAST-LIO process
        self.recorder = None    # the ros2 bag record process
        self.bag_dir = None     # where the current recording goes
        self.started_at = None  # time.monotonic() of the last start
        self.odom_time = None   # time.monotonic() of the last odometry
        self.lock = threading.Lock()  # one start, stop or check at a time
        self.saving = threading.Lock()  # one save_map at a time

        # Reentrant + multithreaded: start waits for odometry, which arrives in another callback.
        group = ReentrantCallbackGroup()
        self.create_subscription(Odometry, self.odom_topic, self.odom, qos_profile_sensor_data,
                                 callback_group=group)
        self.create_service(Trigger, '/fastlio/start', self.start, callback_group=group)
        self.create_service(Trigger, '/fastlio/stop', self.stop, callback_group=group)
        self.create_service(Trigger, '/fastlio/status', self.status, callback_group=group)
        self.create_service(Trigger, '/fastlio/save_map', self.save_map, callback_group=group)
        self.create_timer(1.0, self.check, callback_group=group)
        if not self.config:
            self.get_logger().warn('fastlio_config is empty: FAST-LIO would start with its defaults')
        recording = f'records its map to {self.maps_dir}/fastlio_bags' if self.record_map else 'no map recording'
        self.get_logger().info(f'Ready, FAST-LIO is off ({recording}). Start it with /fastlio/start')

    def odom(self, msg):
        self.odom_time = time.monotonic()

    def running(self):
        return self.process is not None and self.process.poll() is None

    def recording(self):
        return self.recorder is not None and self.recorder.poll() is None

    # --- services ---

    def start(self, request, response):
        with self.lock:
            if self.running():
                return self.reply(response, True, 'FAST-LIO is already running')
            command = ['ros2', 'run', 'fast_lio', 'fastlio_mapping', '--ros-args']
            if self.config:
                command += ['--params-file', self.config]
            command += shlex.split(self.extra_args)
            if self.record_map:
                # The recording first: /Laser_map pieces it misses would be holes in the map.
                self.start_recording()
            self.get_logger().info('Starting: ' + ' '.join(command))
            self.odom_time = None
            self.started_at = time.monotonic()
            # A process group of its own, so stopping it also stops the node under "ros2 run".
            self.process = subprocess.Popen(command, start_new_session=True)
            end = self.started_at + self.start_timeout
            while self.odom_time is None:
                if not self.running():
                    self.stop_recording()
                    return self.reply(response, False,
                                      f'FAST-LIO exited with code {self.process.returncode}')
                if time.monotonic() > end:
                    self.stop_process(self.process, 'FAST-LIO')
                    self.stop_recording()
                    return self.reply(response, False,
                                      f'No {self.odom_topic} within {self.start_timeout:g} s, stopped it '
                                      '(lidar and IMU publishing? use_sim_time right?)')
                time.sleep(0.1)
            message = f'FAST-LIO started, odometry after {time.monotonic() - self.started_at:.1f} s'
            if self.record_map:
                message += f', recording its map to {self.bag_dir}'
            return self.reply(response, True, message)

    def stop(self, request, response):
        with self.lock:
            if not self.running() and not self.recording():
                return self.reply(response, True, 'FAST-LIO is not running')
            message = 'FAST-LIO stopped'
            if self.running():
                message += f' (exit code {self.stop_process(self.process, "FAST-LIO")})'
            if self.recording():
                self.stop_recording()
                message += f', map recorded in {self.bag_dir}'
            return self.reply(response, True, message)

    def status(self, request, response):
        if not self.running():
            return self.reply(response, False, 'FAST-LIO is off', log=False)
        up = time.monotonic() - self.started_at
        if self.odom_time is None:
            message = f'FAST-LIO running for {up:.0f} s, no odometry yet'
        else:
            message = (f'FAST-LIO running for {up:.0f} s, '
                       f'last odometry {time.monotonic() - self.odom_time:.1f} s ago')
        if self.recording():
            message += f', recording to {self.bag_dir}'
        elif self.record_map:
            message += ', NOT recording (the recorder stopped)'
        return self.reply(response, True, message, log=False)

    def save_map(self, request, response):
        """The last recording (after a container restart: the newest folder) to <folder>.pcd."""
        if not self.saving.acquire(blocking=False):
            return self.reply(response, False, 'A map is already being saved')
        try:
            folder = Path(self.bag_dir) if self.bag_dir else None
            if folder is None or not folder.exists():
                folders = sorted(p for p in (Path(self.maps_dir) / 'fastlio_bags').glob('*') if p.is_dir())
                if not folders:
                    return self.reply(response, False, f'No recording in {self.maps_dir}/fastlio_bags')
                folder = folders[-1]
            out = folder.with_suffix('.pcd')
            self.get_logger().info(f'Saving the map of {folder} to {out}')
            done = subprocess.run(['ros2', 'run', 'fastlio_manager', 'bag_to_map', str(folder), '-o', str(out)],
                                  capture_output=True, text=True)
            still_recording = self.recording() and folder == Path(self.bag_dir)
            lines = done.stdout.strip().splitlines()
            message = lines[-1] if lines else ''  # '<out>: N points in map'
            if done.returncode != 0 or message.endswith(': 0 points in map'):
                out.unlink(missing_ok=True)
                if still_recording:
                    return self.reply(response, False, 'Nothing on disk yet: the recorder writes each time '
                                      f'{self.bag_cache} bytes have gathered; try again later or after stop')
                why = (lines + done.stderr.strip().splitlines())[-1:]
                return self.reply(response, False, f'No map in {folder}: {" ".join(why)}')
            if still_recording:
                message += ' (still recording: what is not on disk yet is missing)'
            return self.reply(response, True, message)
        finally:
            self.saving.release()

    # --- once a second ---

    def check(self):
        """FAST-LIO stopped by itself: stop the recording too, so the bag closes cleanly."""
        if not self.lock.acquire(blocking=False):
            return  # a start or stop is under way
        try:
            if self.process is not None and not self.running() and self.recording():
                self.get_logger().warn(f'FAST-LIO exited by itself (code {self.process.returncode}), '
                                       'stopping the recording')
                self.stop_recording()
        finally:
            self.lock.release()

    # --- helpers ---

    def start_recording(self):
        self.bag_dir = str(Path(self.maps_dir) / 'fastlio_bags' / datetime.now().strftime('%Y-%m-%d_%H-%M-%S'))
        Path(self.bag_dir).parent.mkdir(parents=True, exist_ok=True)
        command = ['ros2', 'bag', 'record', '/Laser_map', '/tf', '/tf_static',
                   '--max-cache-size', str(self.bag_cache), '-d', str(self.bag_split), '-o', self.bag_dir]
        self.get_logger().info('Recording: ' + ' '.join(command))
        self.recorder = subprocess.Popen(command, start_new_session=True)
        time.sleep(1.0)  # let it come up before FAST-LIO publishes

    def stop_recording(self):
        if self.recording():
            self.stop_process(self.recorder, 'recording')
            self.get_logger().info(f'Map recorded in {self.bag_dir}')

    def stop_process(self, process, name):
        """Ctrl+C to the process group; SIGKILL if it is still there after stop_timeout."""
        self.get_logger().info(f'Stopping {name}')
        os.killpg(process.pid, signal.SIGINT)
        try:
            return process.wait(timeout=self.stop_timeout)
        except subprocess.TimeoutExpired:
            self.get_logger().warn(f'{name} still running after {self.stop_timeout:g} s, killing it')
            os.killpg(process.pid, signal.SIGKILL)
            return process.wait()

    def reply(self, response, ok, message, log=True):
        response.success, response.message = ok, message
        # One logging call per severity: rclpy refuses a call site whose severity changes, and the
        # node would die (seen: a failed save_map, then a start).
        if log and ok:
            self.get_logger().info(message)
        elif log:
            self.get_logger().error(message)
        return response


def main():
    rclpy.init()
    node = Manager()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C, or SIGTERM (docker stop)
        pass
    finally:
        # The container stops: FAST-LIO and the recording go with it, cleanly.
        if node.running():
            node.stop_process(node.process, 'FAST-LIO')
        node.stop_recording()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
