#!/usr/bin/env python3
# Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
"""Run the earlier Python filter (Node 2, v3.4.9) on simulated scans.

The original file is not changed. Its ROS imports are replaced by small
stand-ins, its scan callback is called once per scan, and its outputs are
written in the format that 'trayecto_bench score' reads (docs/EXPERIMENTS.md).

    trayecto_bench dump  --scenario stop:10 --seed 1 --out scans.bin
    run_node2.py --node path/to/dynamic_static_filter.py scans.bin out.bin
    trayecto_bench score --scenario stop:10 --seed 1 --method node2 --in out.bin

Conditions of this comparison: the node runs with its default parameters,
receives the pose of every scan in time, and has no occupancy grid, so its
optional map evidence is not used.
"""

import argparse
import importlib.util
import struct
import sys
import time
import types

import numpy as np


class Anything:
    """Accepts every attribute, call and argument, and does nothing."""

    def __init__(self, *args, **kwargs):
        self.__dict__.update(kwargs)

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = Anything()
        object.__setattr__(self, name, value)
        return value

    def __call__(self, *args, **kwargs):
        return Anything()

    def __iter__(self):
        return iter(())


class AnyType(type):
    """Class whose unknown attributes (constants, factories) also work."""

    def __getattr__(cls, name):
        if name.startswith('__'):
            raise AttributeError(name)
        return Anything()


class Message(Anything, metaclass=AnyType):
    """Stand-in for every message type."""


class LaserScan(Anything, metaclass=AnyType):
    """Laser scan with real fields."""

    def __init__(self):
        super().__init__()
        self.header = types.SimpleNamespace(
            frame_id='laser', stamp=types.SimpleNamespace(sec=0, nanosec=0))
        self.angle_min = self.angle_max = self.angle_increment = 0.0
        self.time_increment = self.scan_time = 0.0
        self.range_min = self.range_max = 0.0
        self.ranges = []
        self.intensities = []


class Publisher:
    """Keeps the last message."""

    def __init__(self, topic):
        self.topic = topic
        self.last = None

    def publish(self, message):
        self.last = message


class FakeNode:
    """The part of rclpy.node.Node that the filter uses."""

    stamp = 0.0

    def __init__(self, name):
        self._values = {}

    def declare_parameter(self, name, default):
        self._values[name] = default

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._values[name])

    def add_on_set_parameters_callback(self, callback):
        pass

    def create_subscription(self, *args, **kwargs):
        pass

    def create_timer(self, *args, **kwargs):
        pass

    def create_publisher(self, message_type, topic, qos):
        return Publisher(topic)

    def get_logger(self):
        return Anything()

    def get_clock(self):
        def now():
            return types.SimpleNamespace(
                nanoseconds=int(self.stamp * 1e9), to_msg=Anything)
        return types.SimpleNamespace(now=now)


def install_stand_ins():
    """Provide the modules that the node imports."""
    def module(name, **content):
        m = types.ModuleType(name)
        m.__dict__.update(content)
        sys.modules[name] = m

    module('rclpy', init=Anything(), shutdown=Anything())
    module('rclpy.node', Node=FakeNode)
    module('rclpy.duration', Duration=Message)
    module('rclpy.time', Time=Message)
    module('rclpy.executors', MultiThreadedExecutor=Message)
    module('rclpy.callback_groups', MutuallyExclusiveCallbackGroup=Message)
    module('rclpy.qos', QoSProfile=Message, ReliabilityPolicy=Message,
           HistoryPolicy=Message, DurabilityPolicy=Message)
    module('rcl_interfaces')
    module('rcl_interfaces.msg', SetParametersResult=Message)
    module('sensor_msgs')
    module('sensor_msgs.msg', LaserScan=LaserScan)
    module('nav_msgs')
    module('nav_msgs.msg', OccupancyGrid=Message)
    module('std_msgs')
    module('std_msgs.msg', Bool=Message, ColorRGBA=Message, String=Message)
    module('visualization_msgs')
    module('visualization_msgs.msg', Marker=Message, MarkerArray=Message)
    module('geometry_msgs')
    module('geometry_msgs.msg', Point=Message, Vector3=Message)
    module('tf2_ros', Buffer=Message, TransformListener=Message,
           LookupException=Exception, ConnectivityException=Exception,
           ExtrapolationException=Exception)


def load_node(path):
    """Create the filter from its source file."""
    install_stand_ins()
    spec = importlib.util.spec_from_file_location('node2', path)
    source = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(source)
    base = source.FreeSpaceDynamicFilter

    class Adapted(base):
        """Reads the pose from a variable instead of TF."""

        pose = None

        def _get_pose(self, header):
            return None if self.pose is None else (*self.pose, False)

    # The dynamic scan is needed to know which returns were called dynamic.
    Adapted._PARAMS = [
        (name, True if name == 'publish_dynamic_scan' else default)
        for name, default in base._PARAMS]
    return Adapted()


def main():
    """Convert one file of scans into one file of outputs."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--node', required=True, help='source file of Node 2')
    parser.add_argument('scans')
    parser.add_argument('output')
    args = parser.parse_args()

    node = load_node(args.node)
    data = open(args.scans, 'rb').read()
    n_scans, n_rays = struct.unpack_from('<ii', data, 0)
    angle_min, increment, range_min, range_max = struct.unpack_from(
        '<dddd', data, 8)
    offset = 40

    with open(args.output, 'wb') as out:
        for _ in range(n_scans):
            stamp, has_pose, x, y, yaw = struct.unpack_from('<ddddd', data, offset)
            offset += 40
            ranges = np.frombuffer(data, '<f4', n_rays, offset)
            offset += 4 * n_rays

            scan = LaserScan()
            scan.header.stamp.sec = int(stamp)
            scan.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
            scan.angle_min = angle_min
            scan.angle_max = angle_min + (n_rays - 1) * increment
            scan.angle_increment = increment
            scan.range_min = range_min
            scan.range_max = range_max
            scan.ranges = ranges.tolist()
            FakeNode.stamp = stamp
            node.pose = (x, y, yaw) if has_pose else None

            begin = time.perf_counter()
            node._scan_cb(scan)
            elapsed_ms = 1e3 * (time.perf_counter() - begin)

            valid = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
            static = valid & (np.asarray(node.static_pub.last.ranges) < range_max)
            dynamic = valid & (np.asarray(node.dynamic_pub.last.ranges) < range_max)
            labels = np.zeros(n_rays, np.uint8)
            labels[valid] = 4                  # withheld from both
            labels[dynamic] = 2
            labels[static] = 1                 # in the static scan: this decides

            # The tracks that the node itself would draw.
            tracks = [t for t in node.tracks
                      if t.seen_frames >= int(node.confirm_seen)
                      and t.lost_frames <= int(node.marker_coast_frames)]
            out.write(struct.pack('<d', elapsed_ms))
            out.write(labels.tobytes())
            out.write(struct.pack('<i', len(tracks)))
            for t in tracks:
                out.write(struct.pack(
                    '<iiidddd', t.track_id, 1, int(t.lost_frames > 0),
                    t.position[0], t.position[1], t.velocity[0], t.velocity[1]))


if __name__ == '__main__':
    main()
