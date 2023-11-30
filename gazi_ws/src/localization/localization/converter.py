#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from novatel_oem7_msgs.msg import INSPVA
import pymap3d as pm

class NovatelConverterNode(Node):

    def __init__(self):
        super().__init__('novatel_converter_node')

        # Subscription to the INSPVA topic
        self.subscription = self.create_subscription(
            INSPVA,
            'novatel_top/inspva',
            self.listener_callback,
            10)

        # Publishers for X and Y positions
        self.pos_x_publisher = self.create_publisher(Float64, '/gazi/position_x', 10)
        self.pos_y_publisher = self.create_publisher(Float64, '/gazi/position_y', 10)

    def listener_callback(self, msg):
        # Extracting latitude, longitude, and height from the received message
        latitude = msg.latitude
        longitude = msg.longitude
        height = msg.height

        # Set your reference latitude, longitude, and altitude
        reference_latitude = 45.618974079378670
        reference_longitude = 9.281181751068655
        reference_height = 182.9

        # Convert to meters using pymap3d library
        x, y, z = pm.geodetic2enu(
            latitude, longitude, height,
            reference_latitude, reference_longitude, reference_height
        )

        # Log ENU coordinates
        self.get_logger().info(f'ENU Coordinates: X={x}, Y={y}, Z={z}')

        # Create Float64 messages for X and Y positions
        position_x_msg = Float64()
        position_x_msg.data = x

        position_y_msg = Float64()
        position_y_msg.data = y

        # Publish X and Y positions
        self.pos_x_publisher.publish(position_x_msg)
        self.pos_y_publisher.publish(position_y_msg)

def main(args=None):
    # Initialize the ROS2 Python client library
    rclpy.init(args=args)

    # Create an instance of the NovatelConverterNode class
    novatel_converter_node = NovatelConverterNode()

    try:
        # Spin the node to process messages
        rclpy.spin(novatel_converter_node)
    except KeyboardInterrupt:
        pass

    # Destroy the node explicitly
    novatel_converter_node.destroy_node()

    # Shutdown the ROS2 client library
    rclpy.shutdown()

if __name__ == '__main__':
    # Entry point for the script
    main()
