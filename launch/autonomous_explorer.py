#!/usr/bin/env python3

import math
import os
import random
import signal
import struct
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class AutonomousExplorer(Node):

    FRONT_MIN, FRONT_MAX = 150, 210
    LEFT_MIN,  LEFT_MAX  = 240, 300
    RIGHT_MIN, RIGHT_MAX =  60, 120

    FWD  = 0.25
    TURN = 0.65
    STOP = 0.55
    SLOW = 0.90
    SIDE = 0.35
    COLLISION_JUMP_THRESHOLD = 0.15

    def __init__(self):
        super().__init__('autonomous_explorer')

        self._cmd_pub  = self.create_publisher(Twist, '/cmd_vel', 10)
        self._scan_sub = self.create_subscription(LaserScan,      '/scan', self._scan_cb, 10)
        self._odom_sub = self.create_subscription(Odometry,       '/odom', self._odom_cb, 10)

        # Subscribe to /map directly — store the latest map in memory.
        # This is the key fix: we hold the map data ourselves so we can
        # write it to disk at any time, even after slam_toolbox has shut down.
        # TRANSIENT_LOCAL = keep last message for late subscribers.
        # This is required for /map — slam_toolbox publishes it infrequently
        # and we must receive it even if we subscribe after the last publish.
        map_qos = rclpy.qos.QoSProfile(
            depth=1,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
        )
        self._map_sub  = self.create_subscription(
            OccupancyGrid, '/map', self._map_cb, map_qos)
        self._latest_map = None   # stores the most recent OccupancyGrid message

        self._state     = 'forward'
        self._state_end = 0.0
        self._heading   = 0.0
        self._t0        = time.time()

        self._map_path = os.path.expanduser('~/ros2_ws/src/my_robot/maps/map')
        os.makedirs(os.path.dirname(self._map_path), exist_ok=True)

        self._last_save     = time.time()
        self._save_interval = 120.0   # 2 minutes

        self._prev_x = None
        self._prev_y = None

        self.get_logger().info('Explorer started.')
        self.get_logger().info(f'Auto-saves every {int(self._save_interval)}s  →  {self._map_path}.*')
        self.get_logger().info('Ctrl+C  →  stops robot and saves final map.')

    # ── map subscriber ────────────────────────────────────────────────────────

    def _map_cb(self, msg: OccupancyGrid):
        """Store every map update in memory. No disk I/O here."""
        self._latest_map = msg

    # ── direct map writer (pure Python, no subprocess) ────────────────────────

    def save_map_now(self, label=''):
        """
        Write _latest_map to disk as a .pgm image + .yaml metadata file.

        WHY we do this instead of calling map_saver_cli:
          map_saver_cli is a separate process. It needs to:
            1. start up
            2. connect to ROS2
            3. subscribe to /map
            4. wait for a message
            5. write the file
          On Ctrl+C, slam_toolbox shuts down in parallel, so step 4 fails.

          Here we already have the map in self._latest_map (stored every time
          /map is published). We write it directly — no ROS2 connection needed,
          works even if every other node is dead.

        PGM format (Portable GrayMap):
          Header line:  P5          (binary grayscale)
          Width Height: e.g. 720 480
          Max value:    255
          Data:         one byte per pixel, row by row top-to-bottom
            OccupancyGrid value  →  pixel byte
              -1  (unknown)      →  205  (grey)
               0  (free)         →  254  (white)
             100  (occupied)     →    0  (black)
             1-99 (mixed)        →  linear interpolation
        """
        tag = f'[{label}] ' if label else ''

        if self._latest_map is None:
            self.get_logger().error(
                f'{tag}Cannot save — no /map message received yet. '
                'Is slam_toolbox running?')
            return False

        grid = self._latest_map
        w    = grid.info.width
        h    = grid.info.height
        res  = grid.info.resolution
        ox   = grid.info.origin.position.x
        oy   = grid.info.origin.position.y
        data = grid.data   # flat list of int8, length = w*h

        # ── build pixel bytes ──────────────────────────────────────────────
        # OccupancyGrid stores rows from bottom to top (ROS convention).
        # PGM stores rows from top to bottom.
        # We flip vertically so the saved image matches what RViz shows.
        pixels = bytearray(w * h)
        for row in range(h):
            for col in range(w):
                ros_idx = row * w + col          # ROS: row 0 = bottom
                pgm_idx = (h - 1 - row) * w + col  # PGM: row 0 = top
                val = data[ros_idx]
                if val == -1:
                    pixels[pgm_idx] = 205        # unknown → grey
                elif val == 0:
                    pixels[pgm_idx] = 254        # free    → white
                else:
                    # occupied (1–100): scale so 100 → 0 (black)
                    pixels[pgm_idx] = int((100 - val) * 2.54)

        # ── write .pgm ────────────────────────────────────────────────────
        pgm_path  = self._map_path + '.pgm'
        yaml_path = self._map_path + '.yaml'

        try:
            with open(pgm_path, 'wb') as f:
                header = f'P5\n{w} {h}\n255\n'.encode()
                f.write(header)
                f.write(bytes(pixels))

            # ── write .yaml ───────────────────────────────────────────────
            with open(yaml_path, 'w') as f:
                f.write(f'image: map.pgm\n')
                f.write(f'resolution: {res}\n')
                f.write(f'origin: [{ox:.6f}, {oy:.6f}, 0.0]\n')
                f.write(f'negate: 0\n')
                f.write(f'occupied_thresh: 0.65\n')
                f.write(f'free_thresh: 0.25\n')

            self.get_logger().info(
                f'{tag}Map saved  ({w}×{h} px, res={res} m/px):\n'
                f'    {pgm_path}\n'
                f'    {yaml_path}')
            return True

        except OSError as e:
            self.get_logger().error(f'{tag}Failed to write map: {e}')
            return False

    # ── stop robot ────────────────────────────────────────────────────────────

    def stop_robot(self):
        stop = Twist()
        for _ in range(8):
            self._cmd_pub.publish(stop)
            time.sleep(0.05)
        self.get_logger().info('Robot stopped.')

    # ── navigation helpers ────────────────────────────────────────────────────

    def _set_state(self, state, duration=0.0):
        self._state     = state
        self._state_end = time.time() + duration

    def _range_min(self, ranges, lo, hi):
        valid = [r for r in ranges[lo:hi + 1] if math.isfinite(r) and r > 0.01]
        return min(valid) if valid else float('inf')

    # ── collision detection ───────────────────────────────────────────────────

    def _odom_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self._prev_x is not None:
            jump = math.hypot(x - self._prev_x, y - self._prev_y)
            if jump > self.COLLISION_JUMP_THRESHOLD and self._state != 'recovering':
                self.get_logger().warn(
                    f'Collision detected — jumped {jump:.3f} m. Pausing...')
                q    = msg.pose.pose.orientation
                siny = 2.0 * (q.w * q.z + q.x * q.y)
                cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                self._heading = math.atan2(siny, cosy)
                self._set_state('recovering', 2.5)

        self._prev_x = x
        self._prev_y = y

    # ── main scan callback ────────────────────────────────────────────────────

    def _scan_cb(self, msg):
        if not msg.ranges:
            return

        ranges = msg.ranges
        now    = time.time()
        total  = now - self._t0

        front = self._range_min(ranges, self.FRONT_MIN, self.FRONT_MAX)
        left  = self._range_min(ranges, self.LEFT_MIN,  self.LEFT_MAX)
        right = self._range_min(ranges, self.RIGHT_MIN, self.RIGHT_MAX)

        cmd = Twist()

        if self._state == 'recovering':
            if now < self._state_end:
                cmd.linear.x = -0.1 if front < self.STOP else 0.0
            else:
                self.get_logger().info('Recovery complete — resuming.')
                self._set_state('forward', 0)

        elif self._state == 'forward':
            if front < self.STOP:
                dur = random.uniform(1.0, 2.0)
                self._set_state('turn_left' if left > right else 'turn_right', dur)
            else:
                cmd.linear.x = self.FWD * (0.6 if front < self.SLOW else 1.0)
                if   left  < self.SIDE: cmd.angular.z = -0.35
                elif right < self.SIDE: cmd.angular.z =  0.35
                if int(total) % 10 == 0 and total > 2.0:
                    self._set_state(
                        'turn_left' if random.random() > 0.5 else 'turn_right',
                        random.uniform(0.6, 1.8))

        elif self._state in ('turn_left', 'turn_right'):
            if now < self._state_end and front <= self.STOP + 0.2:
                cmd.angular.z = self.TURN if self._state == 'turn_left' else -self.TURN
            else:
                self._set_state('forward', 0)

        elif self._state == 'backup':
            if now < self._state_end:
                cmd.linear.x = -0.15
            else:
                self._set_state('turn_left' if left >= right else 'turn_right', 2.0)

        if front < 0.22 and self._state not in ('backup', 'recovering'):
            self._set_state('backup', 1.5)
            cmd = Twist()
            cmd.linear.x = -0.15

        self._cmd_pub.publish(cmd)

        # 2-minute auto-save — update timer BEFORE saving to block re-entry
        if now - self._last_save >= self._save_interval:
            self._last_save = now
            self.save_map_now(label='AUTO-SAVE')


# ── entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = AutonomousExplorer()

    def on_shutdown(signum, frame):
        node.get_logger().info('Ctrl+C received — stopping robot and saving map...')
        node.stop_robot()
        node.save_map_now(label='SHUTDOWN')   # pure Python, always works
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(0)

    signal.signal(signal.SIGINT,  on_shutdown)
    signal.signal(signal.SIGTERM, on_shutdown)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node.stop_robot()
            node.save_map_now(label='FINAL')
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
