#!/usr/bin/env python3
# Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
"""Record what the filter publishes into two CSV files, for the paper.

    ros2 run trayecto_benchmark record_outputs.py --ros-args -p folder:=run_01

If the topics were renamed, add -p stats_topic:=... -p tracks_topic:=...

stats.csv holds one row per scan (returns per label, state of the pose guard,
processing time) and tracks.csv one row per object and scan. Stop with Ctrl+C.
"""

import csv
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from trayecto_msgs.msg import FilterStats, TrackArray

STATS = [
    'scans', 'warming_up', 'has_pose', 'guard_state', 'guard_shift_m', 'guard_shift_rad',
    'guard_corrections', 'memory_resets', 'returns_static', 'returns_moving', 'returns_paused',
    'returns_pending', 'active_tracks', 'time_total_ms', 'time_guard_ms', 'time_tracking_ms',
    'time_memory_ms']
TRACK = [
    'id', 'state', 'occluded', 'x', 'y', 'vx', 'vy', 'speed', 'heading', 'position_stddev',
    'velocity_stddev', 'size', 'age', 'time_in_state', 'proof_required', 'points']


def seconds(stamp):
    """Time of a message header in seconds."""
    return f'{stamp.sec}.{stamp.nanosec:09d}'


class Recorder(Node):
    """Writes every message as rows."""

    def __init__(self):
        super().__init__('trayecto_recorder')
        folder = self.declare_parameter('folder', 'trayecto_run').value
        os.makedirs(folder, exist_ok=True)
        self.files = [
            open(os.path.join(folder, name), 'w', newline='', encoding='utf-8')
            for name in ('stats.csv', 'tracks.csv')]
        self.stats, self.tracks = (csv.writer(f) for f in self.files)
        self.stats.writerow(['stamp', *STATS])
        self.tracks.writerow(['stamp', 'frame', *TRACK])
        stats_topic = self.declare_parameter('stats_topic', 'trayecto/stats').value
        tracks_topic = self.declare_parameter('tracks_topic', 'trayecto/tracks').value
        # Best effort receives from reliable and best-effort publishers alike.
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(FilterStats, stats_topic, self.on_stats, qos)
        self.create_subscription(TrackArray, tracks_topic, self.on_tracks, qos)
        self.get_logger().info(f'Recording into {os.path.abspath(folder)}')

    def on_stats(self, m):
        """Write one row per scan."""
        self.stats.writerow([seconds(m.header.stamp), *(getattr(m, f) for f in STATS)])

    def on_tracks(self, m):
        """Write one row per object."""
        for t in m.tracks:
            self.tracks.writerow([
                seconds(m.header.stamp), m.header.frame_id, t.id, t.state, t.occluded,
                t.position.x, t.position.y, t.velocity.x, t.velocity.y,
                *(getattr(t, f) for f in TRACK[7:])])

    def close(self):
        """Close the files."""
        for f in self.files:
            f.close()


def main():
    """Record until interrupted."""
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
