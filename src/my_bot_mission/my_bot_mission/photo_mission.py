"""Capstone mission: home -> survey point (photos) -> home, with retries and metrics."""
import csv
import math
import os
from datetime import datetime

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image

CSV_FIELDS = [
    'run', 'started', 'success', 'total_time_s', 'failure_reason',
    'to_target_ok', 'to_target_time_s', 'to_target_attempts', 'to_target_recoveries',
    'photos_saved',
    'home_ok', 'home_time_s', 'home_attempts', 'home_recoveries',
]


def make_pose(node: Node, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def seconds_since(node: Node, start: Time) -> float:
    return (node.get_clock().now() - start).nanoseconds / 1e9


class PhotoMission(Node):
    def __init__(self):
        super().__init__('photo_mission')
        p = self.declare_parameter
        self.home = (p('home_x', 0.0).value, p('home_y', 0.0).value, p('home_yaw', 0.0).value)
        self.target = (p('target_x', 2.0).value, p('target_y', -1.5).value,
                       p('target_yaw', 0.0).value)
        self.runs = p('runs', 1).value
        self.photos_per_stop = p('photos_per_stop', 4).value
        self.max_attempts = p('max_attempts', 3).value
        self.leg_timeout = p('leg_timeout_sec', 120.0).value
        self.output_dir = os.path.expanduser(p('output_dir', '~/capstone_runs').value)
        os.makedirs(self.output_dir, exist_ok=True)
        self.csv_path = os.path.join(self.output_dir, 'runs.csv')

        self.bridge = CvBridge()
        self.latest_image = None
        self.nav = BasicNavigator()
        self.image_sub = self.nav.create_subscription(
            Image, 'camera/image_raw', self.on_image, 1)


    # ------------------------------------------------------------------ camera
    def on_image(self, msg: Image):
        self.latest_image = msg

    def capture(self, path: str, settle_sec: float = 0.5, timeout_sec: float = 5.0) -> bool:
        """Save the first frame stamped at least `settle_sec` after this call."""
        nav = self.nav                                   # the node that is always spun
        rclpy.spin_once(nav, timeout_sec=0.1)           # make sure its sim clock is current
        requested = nav.get_clock().now()
        fresh_after = requested + Duration(seconds=settle_sec)
        while rclpy.ok() and seconds_since(nav, requested) < timeout_sec:
            rclpy.spin_once(nav, timeout_sec=0.1)
            img = self.latest_image
            if img is not None and Time.from_msg(img.header.stamp) >= fresh_after:
                frame = self.bridge.imgmsg_to_cv2(img, desired_encoding='bgr8')
                stamp = Time.from_msg(img.header.stamp).nanoseconds / 1e9
                self.get_logger().info(f'frame stamp {stamp:.2f} s, '
                                       f'requested {requested.nanoseconds / 1e9:.2f} s')
                return cv2.imwrite(path, frame)
        self.get_logger().warn(f'No fresh camera frame within {timeout_sec:.0f} s')
        return False

    # -------------------------------------------------------------- navigation
    def wait_for_task(self, timeout_sec: float):
        """Block until the current Nav2 task finishes or times out. Returns (result, recoveries)."""
        start = self.nav.get_clock().now()
        recoveries = 0
        while not self.nav.isTaskComplete():
            feedback = self.nav.getFeedback()
            if feedback is not None and hasattr(feedback, 'number_of_recoveries'):
                recoveries = max(recoveries, feedback.number_of_recoveries)
            if seconds_since(self.nav, start) > timeout_sec:
                self.get_logger().warn(f'Task exceeded {timeout_sec:.0f} s, cancelling')
                self.nav.cancelTask()
                return 'timeout', recoveries
        return self.nav.getResult(), recoveries

    def navigate(self, name: str, x: float, y: float, yaw: float) -> dict:
        """Navigate with retries. Between attempts: clear costmaps + spin (recovery)."""
        start = self.nav.get_clock().now()
        total_recoveries = 0
        reason = ''
        for attempt in range(1, self.max_attempts + 1):
            self.get_logger().info(f'[{name}] attempt {attempt}/{self.max_attempts} '
                                   f'-> ({x:.2f}, {y:.2f})')
            if not self.nav.goToPose(make_pose(self.nav, x, y, yaw)):
                reason = 'goal rejected'
            else:
                result, recoveries = self.wait_for_task(self.leg_timeout)
                total_recoveries += recoveries
                if result == TaskResult.SUCCEEDED:
                    return {'ok': True, 'time_s': seconds_since(self.nav, start),
                            'attempts': attempt, 'recoveries': total_recoveries, 'reason': ''}
                reason = 'timeout' if result == 'timeout' else f'nav result {result}'

            self.get_logger().warn(f'[{name}] attempt {attempt} failed ({reason}); recovering')
            self.nav.clearAllCostmaps()                      # forget stale obstacles
            self.nav.spin(spin_dist=math.pi / 2, time_allowance=15)
            self.wait_for_task(30.0)                         # let the spin finish

        return {'ok': False, 'time_s': seconds_since(self.nav, start),
                'attempts': self.max_attempts, 'recoveries': total_recoveries,
                'reason': f'{name}: {reason} after {self.max_attempts} attempts'}

    # ----------------------------------------------------------------- photos
    def take_photos(self, run_dir: str) -> int:
        saved = 0
        step = 2.0 * math.pi / self.photos_per_stop
        for i in range(self.photos_per_stop):
            path = os.path.join(run_dir, f'photo_{i}.png')
            if self.capture(path):
                saved += 1
                self.get_logger().info(f'Saved {path}')
            if i < self.photos_per_stop - 1:
                self.nav.spin(spin_dist=step, time_allowance=15)
                self.wait_for_task(30.0)
        return saved

    # ------------------------------------------------------------------ mission
    def run_once(self, run_id: int) -> dict:
        started = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        run_dir = os.path.join(self.output_dir, f'run_{run_id:03d}')
        os.makedirs(run_dir, exist_ok=True)
        mission_start = self.nav.get_clock().now()

        leg1 = self.navigate('to_target', *self.target)
        photos = self.take_photos(run_dir) if leg1['ok'] else 0
        leg2 = self.navigate('home', *self.home)             # ALWAYS try to come home

        success = leg1['ok'] and leg2['ok'] and photos == self.photos_per_stop
        reason = leg1['reason'] or leg2['reason'] or (
            '' if photos == self.photos_per_stop else f'only {photos} photos')
        return {
            'run': run_id, 'started': started, 'success': success,
            'total_time_s': round(seconds_since(self.nav, mission_start), 1),
            'failure_reason': reason,
            'to_target_ok': leg1['ok'], 'to_target_time_s': round(leg1['time_s'], 1),
            'to_target_attempts': leg1['attempts'], 'to_target_recoveries': leg1['recoveries'],
            'photos_saved': photos,
            'home_ok': leg2['ok'], 'home_time_s': round(leg2['time_s'], 1),
            'home_attempts': leg2['attempts'], 'home_recoveries': leg2['recoveries'],
        }

    def append_csv(self, row: dict):
        new_file = not os.path.exists(self.csv_path)
        with open(self.csv_path, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            if new_file:
                writer.writeheader()
            writer.writerow(row)

    def execute(self):
        # Tell AMCL where we start (robust even if set_initial_pose is misconfigured),
        # then wait until localization AND navigation are active.
        self.nav.setInitialPose(make_pose(self.nav, *self.home))
        self.nav.waitUntilNav2Active(localizer='amcl')

        for run_id in range(1, self.runs + 1):
            self.get_logger().info(f'========== RUN {run_id}/{self.runs} ==========')
            row = self.run_once(run_id)
            self.append_csv(row)
            if row['success']:
                self.get_logger().info(f'Run {run_id} OK in {row["total_time_s"]} s')
            else:
                self.get_logger().error(f'Run {run_id} FAILED: {row["failure_reason"]}')
        self.get_logger().info(f'Results appended to {self.csv_path}')


def main():
    rclpy.init()
    mission = PhotoMission()
    try:
        mission.execute()
    except KeyboardInterrupt:
        mission.nav.cancelTask()
    finally:
        mission.nav.destroy_node()
        mission.destroy_node()
        rclpy.try_shutdown()