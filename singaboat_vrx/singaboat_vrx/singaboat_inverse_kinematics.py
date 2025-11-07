#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
#from dynamic_reconfigure.server import Server
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist
#from singaboat_vrx.cfg import InverseKinematicsConfig
from singaboat_vrx.common_utilities import constrain
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
################################################################################

class InverseKinematics(Node):
    def __init__(self, name):
        super().__init__(name)
        self.declare_parameters(
            namespace='',
            parameters=[
                ('thrust_factor', 0.0),
                ('v_x_gain', 0.0),
                ('v_y_gain', 0.0),
                ('w_z_gain', 0.0),
                ('half_beam', 0.0),
                ('debug', False)
            ])
        self.print_parameters()
        self.add_on_set_parameters_callback(self.parameters_callback)

        
    
        # Initialize inverse kinematics
        self.config = {} # Inverse kinematics configuration
        # ROS infrastructure
        self.center_thruster_msg = None
        self.left_thruster_msg   = None
        self.right_thruster_msg  = None
        self.center_thruster_pub = None
        self.left_thruster_pub   = None
        self.right_thruster_pub  = None
        self.dyn_reconf_srv      = None
        self.wamv_cmd_vel_sub    = None

    def print_parameters(self):
        # 打印当前参数值
        thrust_factor = self.get_parameter('thrust_factor').value
        v_x_gain = self.get_parameter('v_x_gain').value
        v_y_gain = self.get_parameter('v_y_gain').value
        w_z_gain = self.get_parameter('w_z_gain').value
        half_beam = self.get_parameter('half_beam').value
        debug = self.get_parameter('debug').value
        self.get_logger().info(f"Current Parameters:\n thrust_factor={thrust_factor}\n v_x_gain={v_x_gain}\n v_y_gain={v_y_gain}\n w_z_gain={w_z_gain}\n half_beam={half_beam}\n debug={debug}")


    def parameters_callback(self, params):
        # 处理参数变化的回调函数
        for param in params:
            if param.name == 'kP':
                self.get_logger().info(f'Updated kP to {param.value}')
            elif param.name == 'kI':
                self.get_logger().info(f'Updated kI to {param.value}')
            elif param.name == 'kD':
                self.get_logger().info(f'Updated kD to {param.value}')
            elif param.name == 'goal_tol':
                self.get_logger().info(f'Updated goal_tol to {param.value}')
            elif param.name == 'v_limit':
                self.get_logger().info(f'Updated v_limit to {param.value}')
        
        # 返回结果，指示更新成功
        return SetParametersResult(successful=True)
        

    def inverse_kinematics_callback(self, msg):
        # Log IK input
        print('go to 75')
        print("Lin Vel X: {:.4} m/s".format(msg.linear.x))
        print("Lin Vel Y: {:.4} m/s".format(msg.linear.y))
        print("Ang Vel Z: {:.4} rad/s".format(msg.angular.z))
        print()
        # Comput inverse kinematics
        # Lin_Vel_X
        if msg.linear.x >= 0.0:
            self.left_thruster_msg.data  = self.v_x_gain * msg.linear.x
            self.right_thruster_msg.data = self.v_x_gain * msg.linear.x
        else:
            self.left_thruster_msg.data  = self.thrust_factor * self.v_x_gain * msg.linear.x
            self.right_thruster_msg.data = self.thrust_factor * self.v_x_gain * msg.linear.x
        # Lin_Vel_Y
        if msg.linear.y >= 0.0:
            self.center_thruster_msg.data = self.drag_factor * self.v_y_gain * msg.linear.y
        else:
            self.center_thruster_msg.data = self.thrust_factor * self.drag_factor * self.v_y_gain * msg.linear.y
        # Ang_Vel_Z
        self.left_thruster_msg.data  -= self.w_z_gain * (self.half_beam * msg.angular.z)
        self.right_thruster_msg.data += self.w_z_gain * (self.half_beam * msg.angular.z)
        # Constrain the control commands
        self.center_thruster_msg.data = constrain(self.center_thruster_msg.data, -1.0, 1.0)
        self.left_thruster_msg.data   = constrain(self.left_thruster_msg.data, -1.0, 1.0)
        self.right_thruster_msg.data  = constrain(self.right_thruster_msg.data, -1.0, 1.0)
        # Log IK output
        if self.debug:
            print("Thrust C: {:.4}".format(self.center_thruster_msg.data))
            print("Thrust L: {:.4}".format(self.left_thruster_msg.data))
            print("Thrust R: {:.4}".format(self.right_thruster_msg.data))
            print()
        # Publish messages to WAM-V thrusters
        self.center_thruster_pub.publish(self.center_thruster_msg)
        self.left_thruster_pub.publish(self.left_thruster_msg)
        self.right_thruster_pub.publish(self.right_thruster_msg)

    def config_callback(self, config, level):
        # Handle updated configuration values
        self.thrust_factor = config['thrust_factor'] # Balancing factor for forward & reverse thrust forces
        self.drag_factor   = config['drag_factor'] # Balancing factor for longitudinal & lateral drag forces
        self.v_x_gain      = config['v_x_gain'] # Linear velocity gain along X-axis
        self.v_y_gain      = config['v_y_gain'] # Linear velocity gain along Y-axis
        self.w_z_gain      = config['w_z_gain'] # Angular velocity gain about Z-axis
        self.half_beam     = config['half_beam'] # Half beam width of WAM-V
        self.debug         = config['debug'] # Flag to enable/disable debug messages
        self.config        = config
        return config

################################################################################

def main(args=None):
    rclpy.init(args=args) # 初始化rclpy

    # InverseKinematics class instance
    inverse_kinematics_node = InverseKinematics('singaboat_inverse_kinematics')

    # Dynamic reconfigure server
    #inverse_kinematics_node.dyn_reconf_srv = Server(InverseKinematicsConfig, inverse_kinematics_node.config_callback)

    # Messages
    inverse_kinematics_node.center_thruster_msg = Float32()
    inverse_kinematics_node.left_thruster_msg   = Float32()
    inverse_kinematics_node.right_thruster_msg  = Float32()

    inverse_kinematics_node.center_thruster_pub = inverse_kinematics_node.create_publisher(Float32, '/wamv/thrusters/center_thruster_thrust_cmd', 10)
    #inverse_kinematics_node.left_thruster_pub   = inverse_kinematics_node.create_publisher('/wamv/thrusters/left_thruster_thrust_cmd', Float32, queue_size = 10)
    inverse_kinematics_node.left_thruster_pub   = inverse_kinematics_node.create_publisher(Float32, '/wamv/thrusters/left/thrust', 10)
    #inverse_kinematics_node.right_thruster_pub  = inverse_kinematics_node.create_publisher('/wamv/thrusters/right_thruster_thrust_cmd', Float32, queue_size = 10)
    inverse_kinematics_node.right_thruster_pub  = inverse_kinematics_node.create_publisher(Float32, '/wamv/thrusters/right/thrust', 10)

    # Subscriber
    #inverse_kinematics_node.create_subscription('/wamv/cmd_vel', Twist, inverse_kinematics_node.inverse_kinematics_callback)
    inverse_kinematics_node.wamv_cmd_vel_sub    =inverse_kinematics_node.create_subscription(Twist, '/wamv/cmd_vel', inverse_kinematics_node.inverse_kinematics_callback, 10)
    print('go to 141')
    # Publishers
    #inverse_kinematics_node.center_thruster_pub = inverse_kinematics_node.create_publisher('/wamv/thrusters/center_thruster_thrust_cmd', Float32, queue_size = 10)
    
    print('go to 149')
    rclpy.spin(inverse_kinematics_node)
    print('go to 151')
    rclpy.shutdown()
