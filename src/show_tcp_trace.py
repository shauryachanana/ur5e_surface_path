#!/usr/bin/env python3
"""Publish a recorded tcp_trace.csv as a stationary RViz line."""

import argparse
import csv
import math
import sys

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from visualization_msgs.msg import Marker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    try:
        with open(args.csv_file, newline="") as stream:
            coordinates = [
                tuple(float(row[key]) for key in ("x_m", "y_m", "z_m"))
                for row in csv.DictReader(stream)
            ]
        if len(coordinates) < 2 or not all(math.isfinite(value) for xyz in coordinates for value in xyz):
            parser.error("The trace needs at least two finite XYZ points.")
    except (OSError, KeyError, ValueError, csv.Error) as error:
        parser.error(str(error))

    rclpy.init()
    node = rclpy.create_node("show_tcp_trace")
    try:
        publisher = node.create_publisher(
            Marker, "recorded_tcp_trace_marker",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.ns = "tcp_recorded"
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.004
        marker.color.b = marker.color.a = 1.0
        marker.color.g = 0.65
        marker.points = [Point(x=x, y=y, z=z) for x, y, z in coordinates]
        publisher.publish(marker)
        node.get_logger().info(f"Published {len(marker.points)} recorded points.")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
