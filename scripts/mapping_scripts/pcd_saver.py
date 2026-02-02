#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import open3d as o3d
import numpy as np

class MapSaver(Node):
    def __init__(self):
        super().__init__('map_saver')
        self.subscription = self.create_subscription(
            PointCloud2,
            '/glim_ros/map',
            self.map_callback,
            10
        )
        self.get_logger().info("Subscribed to /glim_ros/map")

    def map_callback(self, msg):
        self.get_logger().info("Received map, converting to PCD...")

        # Convert ROS2 PointCloud2 to list of points
        points_gen = pc2.read_points(msg, skip_nans=True, field_names=("x", "y", "z"))
        points_list = [ [float(x), float(y), float(z)] for x, y, z in points_gen ]

        # Convert to numpy array
        points = np.array(points_list, dtype=np.float64)

        # Create Open3D point cloud
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(points)

        # Save as PCD file
        filename = 'glim_map.pcd'
        o3d.io.write_point_cloud(filename, cloud)
        self.get_logger().info(f"Saved map to {filename}")

        # Shutdown after saving
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = MapSaver()
    rclpy.spin(node)

if __name__ == '__main__':
    main()

