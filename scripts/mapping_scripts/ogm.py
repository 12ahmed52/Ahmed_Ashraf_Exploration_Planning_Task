#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid

import numpy as np
import open3d as o3d
import math


class PCDToOGM(Node):
    def __init__(self):
        super().__init__('pcd_to_ogm')

        # ---------------- HARD-CODED SETTINGS ----------------
        self.pcd_file = '/home/ashraf/carla-ros-bridge/glim_map.pcd'
        self.resolution = 0.2     # meters / cell
        self.frame_id = 'map'

        # Height filter (GROUND REMOVAL)
        self.min_z = -2.2           # remove road/ground
        self.max_z = 3.0           # ignore tall structures
        # -----------------------------------------------------

        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.publisher = self.create_publisher(
            OccupancyGrid,
            '/ogm',
            qos
        )

        self.ogm = self.load_and_convert()
        self.timer = self.create_timer(1.0, self.publish_map)

        self.get_logger().info('PCD → OccupancyGrid (ground filtered)')
        self.get_logger().info(f'Z filter: [{self.min_z}, {self.max_z}] m')

    def load_and_convert(self):
        cloud = o3d.io.read_point_cloud(self.pcd_file)
        points = np.asarray(cloud.points)

        if points.size == 0:
            self.get_logger().error('PCD file is empty')
            return OccupancyGrid()

        # ---------------- HEIGHT FILTER ----------------
        points = points[
            (points[:, 2] > self.min_z) &
            (points[:, 2] < self.max_z)
        ]
        # ------------------------------------------------

        if points.size == 0:
            self.get_logger().error('No points left after Z filtering')
            return OccupancyGrid()

        # Project to XY plane
        xy = points[:, :2]

        min_x, min_y = np.min(xy, axis=0)
        max_x, max_y = np.max(xy, axis=0)

        width  = math.ceil((max_x - min_x) / self.resolution)
        height = math.ceil((max_y - min_y) / self.resolution)

        grid = np.zeros((height, width), dtype=np.int8)

        for x, y in xy:
            gx = int((x - min_x) / self.resolution)
            gy = int((y - min_y) / self.resolution)
            if 0 <= gx < width and 0 <= gy < height:
                grid[gy, gx] = 100

        msg = OccupancyGrid()
        msg.header.frame_id = self.frame_id
        msg.info.resolution = self.resolution
        msg.info.width = width
        msg.info.height = height

        msg.info.origin.position.x = float(min_x)
        msg.info.origin.position.y = float(min_y)
        msg.info.origin.orientation.w = 1.0

        msg.data = grid.flatten().tolist()
        return msg

    def publish_map(self):
        self.ogm.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.ogm)


def main():
    rclpy.init()
    node = PCDToOGM()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
