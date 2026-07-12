#!/usr/bin/env python3
"""
Publishes a MarkerArray that draws a white coordinate grid on the bar table top,
plus text labels of the actual world X/Y coordinates. rviz's built-in Grid display
is square-only and has no labels, so we draw it ourselves.

The grid is aligned to the world frame so the lines fall on real coordinates.
Table top footprint (world frame): X in [0.30, 0.80], Y in [-0.40, 0.40], top z=0.25.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

# Table top extent in the world frame (matches world_to_table in the URDF)
X_MIN, X_MAX = 0.30, 0.80
Y_MIN, Y_MAX = -0.40, 0.40
Z = 0.251            # just above the 0.25 m table surface (avoid z-fighting)
CELL = 0.05          # grid cell size [m]
LABEL_STEP = 0.10    # label every 0.10 m to avoid clutter
WHITE = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)


def _frange(lo, hi, step):
    n = int(round((hi - lo) / step))
    return [round(lo + i * step, 4) for i in range(n + 1)]


class TableGrid(Node):
    def __init__(self):
        super().__init__('table_grid')
        # transient_local so rviz gets the markers even if it subscribes late
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/table_grid', qos)
        self.markers = self._build()
        self.pub.publish(self.markers)
        # republish slowly so it survives an rviz restart
        self.create_timer(2.0, lambda: self.pub.publish(self.markers))
        self.get_logger().info('Publishing table coordinate grid on /table_grid')

    def _build(self) -> MarkerArray:
        arr = MarkerArray()

        # --- grid lines as a single LINE_LIST ---
        lines = Marker()
        lines.header.frame_id = 'world'
        lines.ns = 'table_grid'
        lines.id = 0
        lines.type = Marker.LINE_LIST
        lines.action = Marker.ADD
        lines.scale.x = 0.003          # line width [m]
        lines.color = WHITE
        lines.pose.orientation.w = 1.0
        for x in _frange(X_MIN, X_MAX, CELL):           # lines parallel to Y
            lines.points.append(Point(x=x, y=Y_MIN, z=Z))
            lines.points.append(Point(x=x, y=Y_MAX, z=Z))
        for y in _frange(Y_MIN, Y_MAX, CELL):           # lines parallel to X
            lines.points.append(Point(x=X_MIN, y=y, z=Z))
            lines.points.append(Point(x=X_MAX, y=y, z=Z))
        arr.markers.append(lines)

        # --- coordinate labels ---
        mid = 1
        for x in _frange(X_MIN, X_MAX, LABEL_STEP):     # X values along the +Y edge
            arr.markers.append(self._text(mid, f'{x:.2f}', x, Y_MAX + 0.04))
            mid += 1
        for y in _frange(Y_MIN, Y_MAX, LABEL_STEP):     # Y values along the -X edge
            arr.markers.append(self._text(mid, f'{y:+.2f}', X_MIN - 0.05, y))
            mid += 1
        return arr

    def _text(self, mid, text, x, y) -> Marker:
        m = Marker()
        m.header.frame_id = 'world'
        m.ns = 'table_grid_labels'
        m.id = mid
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.text = text
        m.scale.z = 0.025              # text height [m]
        m.color = WHITE
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = Z
        m.pose.orientation.w = 1.0
        return m


def main(args=None):
    rclpy.init(args=args)
    node = TableGrid()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
