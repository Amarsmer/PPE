#!/usr/bin/env python3

# rclpy
from rclpy.node import Node, QoSProfile
from rclpy.qos import QoSDurabilityPolicy
import rclpy

# Common python libraries
import numpy as np
import time

# ROS2 msg libraries
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Path
from geometry_msgs.msg import Pose

# Custom libraries
from ppe_interfaces.msg import InCtrl
import custom_functions as cf

class Controller(Node):
    def __init__(self):

        super().__init__('control', namespace='ppe')

        self.declare_parameter('nb_thrusters', 8) 
        self.nb_thrusters = self.get_parameter('nb_thrusters').get_parameter_value().integer_value

        self.declare_parameter('dt', 0.05)
        self.dt = self.get_parameter('dt').get_parameter_value().double_value

        self.InCtrl_subscriber = self.create_subscription(InCtrl, '/ppe/InCtrl', self.ctrl_callback, 10)
        self.thruster_input_publisher = self.create_publisher(Float32MultiArray, "/thruster_input", 10)

        self.timer = self.create_timer(self.dt, self.move)

        # B matrix
        B = np.array([[ 0.7071,  0.7071, -0.7071, -0.7071,  0.0,     0.0,     0.0,     0.0   ],
                      [ 0.7071, -0.7071,  0.7071, -0.7071,  0.0,     0.0,     0.0,     0.0   ],
                      [ 0.0,     0.0,     0.0,     0.0,     1.0,     1.0,     1.0,     1.0   ],
                      [ 0.0513, -0.0513,  0.0513, -0.0513, -0.215,   0.215,  -0.215,   0.215 ],
                      [-0.0513, -0.0513,  0.0513,  0.0513, -0.1205, -0.1205,  0.1155,  0.1155],
                      [ 0.1665, -0.1665, -0.1750,  0.1750,  0.0,     0.0,     0.0,     0.0   ]])

        spin = np.diag([1.0, 1.0, -1.0, -1.0, 1.0, -1.0, -1.0, 1.0]) # 1 for CW, -1 for CCW
        self.B = B @ spin

        self.state = None

    def get_time(self):
        s,ns = self.get_clock().now().seconds_nanoseconds()
        return s + ns*1e-9

    def ctrl_callback(self, msg):
        x,y,z,phi,theta,psi,u,v,w,p,q,r = msg.state.data

        # ENU/FLU -> NED/FRD
        psi_ned = (np.pi/2 - psi + np.pi) % (2*np.pi) - np.pi   # wrapped to [-pi, pi]
        self.state = np.array([y, x, -z, phi, -theta, psi_ned, u, -v, -w, p, -q, -r]).reshape(-1,1)

        path = cf.path_enu_to_ned(msg.path)
        
        self.target = cf.compute_target(path, self.dt, quat=False)

    def move(self):
        if self.state is None:
            return

        error = self.state - self.target

        u = np.zeros(self.nb_thrusters).reshape(-1,1)

        # Publish thruster input
        publisher_msg = Float32MultiArray()
        publisher_msg.data = u
        self.thruster_input_publisher.publish(publisher_msg)

rclpy.init()
node = Controller()
rclpy.spin(node)
node.destroy_node()
rclpy.shutdown()