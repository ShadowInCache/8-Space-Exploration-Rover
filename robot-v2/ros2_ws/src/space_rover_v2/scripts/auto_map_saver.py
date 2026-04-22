#!/usr/bin/env python3
"""
Auto Map Saver — subscribes to /map and saves every N seconds.
================================================================
Saves directly from the /map OccupancyGrid topic as a standard
nav2-compatible PGM + YAML pair.  Does NOT need slam_toolbox's
save_map service, so it works as long as slam_toolbox is publishing /map.

Run alongside slam.launch.py (already embedded there, no need to start manually):

    ros2 run space_rover_v2 auto_map_saver.py

ROS parameters:
  save_interval  : seconds between auto-saves  (default 10)
  map_path       : output file prefix           (default ~/mars_map_auto)

Trigger an immediate save at any time:
  ros2 service call /auto_map_saver/save_now std_srvs/srv/Trigger {}
"""

import os
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger


class AutoMapSaver(Node):

    def __init__(self):
        super().__init__('auto_map_saver')

        self.declare_parameter('save_interval', 10)
        self.declare_parameter('map_path', os.path.expanduser('~/mars_map_auto'))

        self._interval = self.get_parameter('save_interval').value
        self._map_path = self.get_parameter('map_path').value

        self._latest_map: OccupancyGrid = None
        self._map_changed = False
        self._save_count = 0

        # Subscribe to /map with transient_local QoS so we get the latest
        # map even if we subscribe after slam_toolbox already published it.
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)

        # Manual-trigger service
        self.create_service(Trigger, '/auto_map_saver/save_now', self._trigger_cb)

        # Periodic save timer
        self.create_timer(float(self._interval), self._auto_save)

        self.get_logger().info(
            f'Auto map saver ready — saving every {self._interval}s to '
            f'{self._map_path}.pgm/.yaml')
        self.get_logger().info(
            'Trigger manual save: '
            'ros2 service call /auto_map_saver/save_now std_srvs/srv/Trigger {}')

    # ------------------------------------------------------------------ #

    def _map_cb(self, msg: OccupancyGrid):
        self._latest_map = msg
        self._map_changed = True

    def _trigger_cb(self, _request, response):
        if self._latest_map is None:
            response.success = False
            response.message = ('No /map received yet — '
                                'is slam_toolbox running and has the robot moved?')
        else:
            ok = self._do_save()
            response.success = ok
            response.message = (f'Saved to {self._map_path}' if ok
                                else 'Save failed — check logs.')
        return response

    def _auto_save(self):
        if self._latest_map is None:
            self.get_logger().warn(
                'No /map topic yet — waiting for slam_toolbox to start publishing. '
                'Make sure slam.launch.py is running and the robot has moved slightly.')
            return
        if not self._map_changed:
            return  # Map hasn't updated since last save — skip
        self._do_save()
        self._map_changed = False

    # ------------------------------------------------------------------ #

    def _do_save(self) -> bool:
        msg = self._latest_map
        if msg is None:
            return False

        width      = msg.info.width
        height     = msg.info.height
        resolution = float(msg.info.resolution)
        origin_x   = float(msg.info.origin.position.x)
        origin_y   = float(msg.info.origin.position.y)

        if width == 0 or height == 0:
            self.get_logger().warn('Map has zero dimensions — skipping save.')
            return False

        # ── Convert OccupancyGrid values to PGM pixel values ─────────── #
        # OccupancyGrid: -1=unknown, 0=free, 100=occupied
        # PGM nav2 convention:
        #   254 = free (white)
        #     0 = occupied (black)
        #   205 = unknown (grey)
        pixels = bytearray(width * height)
        for i, val in enumerate(msg.data):
            if val < 0:          # unknown (-1)
                pixels[i] = 205
            elif val == 0:       # free
                pixels[i] = 254
            elif val >= 65:      # occupied (threshold matches occupied_thresh 0.65)
                pixels[i] = 0
            else:                # partially occupied — scale
                pixels[i] = int(round(254.0 * (1.0 - val / 100.0)))

        # OccupancyGrid row 0 = bottom of map, PGM row 0 = top → flip rows
        flipped = bytearray(width * height)
        for row in range(height):
            src = row * width
            dst = (height - 1 - row) * width
            flipped[dst: dst + width] = pixels[src: src + width]

        # ── Write PGM (binary P5) ─────────────────────────────────────── #
        pgm_path  = self._map_path + '.pgm'
        yaml_path = self._map_path + '.yaml'
        try:
            with open(pgm_path, 'wb') as f:
                f.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
                f.write(bytes(flipped))

            # ── Write YAML ────────────────────────────────────────────── #
            map_meta = {
                'image':           os.path.basename(pgm_path),
                'mode':            'trinary',
                'resolution':      resolution,
                'origin':          [origin_x, origin_y, 0.0],
                'negate':          0,
                'occupied_thresh': 0.65,
                'free_thresh':     0.25,
            }
            with open(yaml_path, 'w') as f:
                yaml.dump(map_meta, f, default_flow_style=False)

        except OSError as exc:
            self.get_logger().error(f'Failed to write map files: {exc}')
            return False

        self._save_count += 1
        self.get_logger().info(
            f'[#{self._save_count}] Map saved — '
            f'{width}×{height} cells @ {resolution:.3f}m/cell → '
            f'{self._map_path}.pgm/.yaml')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = AutoMapSaver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Auto map saver stopped.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
