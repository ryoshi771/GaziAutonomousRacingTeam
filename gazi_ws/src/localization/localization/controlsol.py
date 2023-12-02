#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from autonoma_msgs.msg import VehicleInputs
from autonoma_msgs.msg import VehicleData, PowertrainData
import pandas as pd
import numpy as np
import math
import os

class ControlNode(Node):

    def __init__(self):
        super().__init__('control_node')

        # Subscriptions for position, speed, and powertrain data
        self.x_subscription = self.create_subscription(Float64, '/gazi/position_x', self.pos_x_callback, 10)
        self.y_subscription = self.create_subscription(Float64, '/gazi/position_y', self.pos_y_callback, 10)
        self.speed_subscription = self.create_subscription(VehicleData, '/vehicle_data', self.speed_callback, 10)
        self.powertrain_subscription = self.create_subscription(PowertrainData, '/powertrain_data', self.pt_callback, 10)

        self.npc_pos_x_subscription = self.create_subscription(
            Float64,
            '/npc/position_x',
            self.npc_pos_x_callback,
            10 
        )

        self.npc_pos_y_subscription = self.create_subscription(
            Float64,
            '/npc/position_y',
            self.npc_pos_y_callback,
            10 
        )

        # Publisher for vehicle inputs
        self.vehicle_inputs_publisher = self.create_publisher(VehicleInputs, '/vehicle_inputs', 10)

        # Initialize variables for position, speed, and control parameters
        self.curr_pos_x = 0
        self.curr_pos_y = 0
        self.reference_speed = 15
        self.current_speed = 0
        self.current_reference_speed = 0
        self.current_gear = 0
        self.current_engine_rpm = 0

        # Initialize lateral control parameters
        self.lateral_error = 0
        self.prev_lateral_error = 0

        # NPC'nin bize olan uzakliklari
        self.npc_curr_pos_x = 0.0
        self.npc_curr_pos_y = 0.0

        # Lateral control gains (proportional and derivative)
        self.kp_steering = 14000
        self.kd_steering = 20000

        # New attribute for brake gain (kd_brake)
        self.kd_brake = 800  # Default value, adjust as needed

        # Load trajectory data from CSV file
        file_path = '/home/ytkaymak/Desktop/gazi_ws/src/localization/localization/traj6.csv'
        csv_data = pd.read_csv(file_path, header=None)
        self.middle_line_x = csv_data.iloc[1, :].to_numpy()
        self.middle_line_y = csv_data.iloc[2, :].to_numpy()
        self.reference_speed_profile = csv_data.iloc[3, :].to_numpy() * 0.88

        file_path_inner = '/home/ytkaymak/Desktop/gazi_ws/src/localization/localization/inner_track_line.csv'
        csv_data_inner = pd.read_csv(file_path_inner, header=None)
        self.inner_line_x = csv_data_inner.iloc[1, :].to_numpy()
        self.inner_line_y = csv_data_inner.iloc[2, :].to_numpy()

        file_path_outer = '/home/ytkaymak/Desktop/gazi_ws/src/localization/localization/outer_track_line.csv'
        csv_data_outer = pd.read_csv(file_path_outer, header=None)
        self.outer_line_x = csv_data_outer.iloc[1, :].to_numpy()
        self.outer_line_y = csv_data_outer.iloc[2, :].to_numpy()

    def pt_callback(self, msg):
        # Callback for powertrain data
        self.current_engine_rpm = msg.engine_rpm
        self.current_gear = msg.current_gear

    def pos_x_callback(self, msg):
        # Callback for X position data
        if msg is not None:
            self.curr_pos_x = msg.data
            self.process_position()

    def pos_y_callback(self, msg):
        # Callback for Y position data
        self.curr_pos_y = msg.data

    def speed_callback(self, msg):
        # Callback for vehicle speed data
        self.current_speed = ((msg.ws_front_left + msg.ws_front_right + msg.ws_rear_left + msg.ws_rear_right) / 4) * 10 / 36

    def calculate_npc_distances_to_track_lines(self):
        # Calculate distances to inner and outer track lines for NPC
        # dist_to_inner_line_npc = np.min(math.sqrt((self.npc_curr_pos_x - self.inner_line_x) ** 2 + (self.npc_curr_pos_y - self.inner_line_y) ** 2))
        # dist_to_outer_line_npc = np.min(math.sqrt((self.npc_curr_pos_x - self.outer_line_x) ** 2 + (self.npc_curr_pos_y - self.outer_line_y) ** 2))
        self.npc_global_x = self.curr_pos_x + self.npc_curr_pos_x
        self.npc_global_y = self.curr_pos_y + self.npc_curr_pos_y
         
        dist_to_inner_line_npc_v = [math.sqrt((self.npc_global_x - i_x) ** 2 + (self.npc_global_y - i_y) ** 2)
                     for i_x, i_y in zip(self.inner_line_x, self.inner_line_y)]
        dist_to_inner_line_npc = np.min(dist_to_inner_line_npc_v)
        
        dist_to_outer_line_npc_v = [math.sqrt((self.npc_global_x - o_x) ** 2 + (self.npc_global_y - o_y) ** 2)
                     for o_x, o_y in zip(self.outer_line_x, self.outer_line_y)]
        dist_to_outer_line_npc = np.min(dist_to_outer_line_npc_v)

        return dist_to_inner_line_npc, dist_to_outer_line_npc

    def process_position(self):
        # Process the vehicle position and calculate lateral error
        distances = [math.sqrt((self.curr_pos_x - x_i) ** 2 + (self.curr_pos_y - y_i) ** 2)
                     for x_i, y_i in zip(self.middle_line_x, self.middle_line_y)]

        min_distance = np.min(distances)
        min_index = np.argmin(distances)
        x_traj_cur = self.middle_line_x[min_index]
        y_traj_cur = self.middle_line_y[min_index]
        self.current_reference_speed = self.reference_speed_profile[min_index]

        if min_index + 1 < len(self.middle_line_x):
            x1_traj_cur = self.middle_line_x[min_index + 1]
            y1_traj_cur = self.middle_line_y[min_index + 1]
        else:
            x1_traj_cur = self.middle_line_x[min_index]
            y1_traj_cur = self.middle_line_y[min_index]

        theta_traj_cur = np.arctan2(y1_traj_cur - y_traj_cur, x1_traj_cur - x_traj_cur)

        error = self.calculate_lateral_error(self.curr_pos_x, self.curr_pos_y, x_traj_cur, y_traj_cur, theta_traj_cur)
        # print(error)
        npc_distance = math.sqrt((self.npc_curr_pos_x) ** 2 + (self.npc_curr_pos_y) ** 2)
        # print(f'NPC Distace: {npc_distance}')

        dist_to_inner_line_npc, dist_to_outer_line_npc = self.calculate_npc_distances_to_track_lines()
        print(f"NPC Distace: {npc_distance}, Dist to Inner Line NPC: {dist_to_inner_line_npc}, Dist to Outer Line NPC: {dist_to_outer_line_npc}")

        if npc_distance < 8.0:
            if dist_to_inner_line_npc < dist_to_outer_line_npc:
                offset = -5.0
            else:
                offset = 5.0
        else:
            offset = 0.0

        # print(offset)

        # Generate vehicle inputs based on lateral error, speed difference, and brake gain
        vehicle_inputs = VehicleInputs()

        if self.current_reference_speed < self.current_speed:
            vehicle_inputs.throttle_cmd = 0.0
            # Use the brake gain parameter (kd_brake) here
            vehicle_inputs.brake_cmd = -self.kd_brake * (self.current_reference_speed - self.current_speed)
        else:
            vehicle_inputs.throttle_cmd = (43.0 + 4 * self.current_gear) * (
                    self.current_reference_speed - self.current_speed)
            vehicle_inputs.brake_cmd = 0.0

        if (self.current_reference_speed - self.current_speed > 0) & (self.current_speed < 20):
            vehicle_inputs.throttle_cmd = 20.0

        # Gear shifting logic based on engine RPM
        if self.current_gear == 1:
            self.current_gear == 2  
        if self.current_engine_rpm > 6000:
            self.current_gear += 1
        if (self.current_engine_rpm < 3000) & (self.current_gear > 1):
            self.current_gear -= 1

        vehicle_inputs.gear_cmd = self.current_gear

        # Calculate and set steering command using PD control
        vehicle_inputs.steering_cmd = -self.kp_steering * (error - offset) / max(self.current_speed ** 2, 10) - self.kd_steering / max(self.current_speed, 10) * (error - self.prev_lateral_error)
        
        # Publish the calculated vehicle inputs
        self.vehicle_inputs_publisher.publish(vehicle_inputs)
        self.prev_lateral_error = error

    def calculate_lateral_error(self, x, y, x_traj_cur, y_traj_cur, theta_traj_cur):
        # Calculate lateral error using the current position and trajectory information
        dx = x - x_traj_cur
        dy = y - y_traj_cur
        error = dy * np.cos(theta_traj_cur) - dx * np.sin(theta_traj_cur)
        return error
    
    def npc_pos_x_callback(self, msg):
        # self.print_npc_pos_x_info(msg)
        self.npc_curr_pos_x = msg.data
        # print(f"NPC Position X: {self.npc_curr_pos_x}")

    def npc_pos_y_callback(self, msg):
        # self.print_npc_pos_y_info(msg)
        self.npc_curr_pos_y = msg.data
        # print(f"NPC Position Y: {self.npc_curr_pos_y}")

    # def print_npc_pos_x_info(self, msg):
    #     self.get_logger().info(f"NPC Position X: {msg.data}")

    # def print_npc_pos_y_info(self, msg):
    #     self.get_logger().info(f"NPC Position Y: {msg.data}")

def main(args=None):
    # Main function to initialize and run the control node
    rclpy.init(args=args)

    control_node = ControlNode()

    try:
        rclpy.spin(control_node)
    except KeyboardInterrupt:
        pass

    control_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
