#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
#import roslaunch
import rospkg
#from dynamic_reconfigure.server import Server
from robot_control_interfaces.msg import Task
from rclpy.utilities import get_default_topic_value
import time
from launch import LaunchDescription
from launch_ros.actions import Node
#from singaboat_vrx.cfg import TaskManagerConfig

################################################################################

info = """

============================================================
      SINGABOAT-VRX | Virtual RobotX (VRX) Competition
============================================================
COMPETITION : Virtual RobotX (VRX) Competition 2022
TEAM NAME   : SINGABOAT-VRX
INSTITUTE   : Nanyang Technological University, Singapore
MEMBERS     : Tanmay Samak, Chinmay Samak and Chern Peng Lee
ADVISOR     : Dr. Ming Xie
============================================================

"""

class VrxTaskManager(Node):

    def __init__(self):
        super().__init__('vrx_task_manager')
        
        self.declare_parameters(
            namespace='',
            parameters=[
                ('task_1_launch_path', '/launch/submissions/vrx_station_keeping.launch'),
                ('task_2_launch_path', '/launch/submissions/vrx_wayfinding.launch'),
                ('task_3_launch_path', '/launch/submissions/vrx_scene_perception.launch'),
                ('task_4_launch_path', '/launch/submissions/vrx_semantic_navigation.launch'),
                ('task_5_launch_path', '/launch/submissions/vrx_gymkhana_challenge.launch'),
                ('task_6_launch_path', '/launch/submissions/vrx_scan_dock_deliver.launch'),
                ('debug'             , Node)
            ])
        print('param load successful')
        # Get configuration values (assuming they are available in some ROS2 parameter server)
        self.debug = self.get_parameter('debug', default_value=False).value

        # Define topic name for task information
        self.task_info_topic = '/vrx/task/info'

        # Define launch file paths based on configuration (assuming stored in parameters)
        self.task_launch_paths = {
            'station_keeping': self.get_parameter('task_1_launch_path').value,
            'wayfinding': self.get_parameter('task_2_launch_path').value,
            'perception': self.get_parameter('task_3_launch_path').value,
            'wildlife': self.get_parameter('task_4_launch_path').value,
            'gymkhana': self.get_parameter('task_5_launch_path').value,
            'scan_dock_deliver': self.get_parameter('task_6_launch_path').value,
        }

        # Create subscription for task information
        self.task_sub = self.create_subscription(
            Task,
            self.task_info_topic,
            self.task_callback,
            10  # Adjust QoS profile if needed
        )


    def task_callback(self, msg):
        if self.debug:
            self.get_logger().info('\nWAITING FOR A VALID VRX TASK...')

        # Wait until message is received (consider timeout if needed)
        task_msg = wait_for_message(self,Task, self.task_info_topic)
        if task_msg is None:
            self.get_logger().error('Failed to receive task message within timeout!')
            return

        # Check task name and launch corresponding launch file
        if task_msg.name == 'station_keeping':
            launch_path = self.task_launch_paths['station_keeping']
            self.launch_task(launch_path)
        elif task_msg.name == 'wayfinding':
            launch_path = self.task_launch_paths['wayfinding']
            self.launch_task(launch_path)
        elif task_msg.name == 'perception':
            launch_path = self.task_launch_paths['perception']
            self.launch_task(launch_path)
        elif task_msg.name == 'wildlife':
            launch_path = self.task_launch_paths['wildlife']
            self.launch_task(launch_path)  
        elif task_msg.name == 'gymkhana':
            launch_path = self.task_launch_paths['gymkhana']
            self.launch_task(launch_path)
        elif task_msg.name == 'scan_dock_deliver':
            launch_path = self.task_launch_paths['scan_dock_deliver']
            self.launch_task(launch_path)  
        # ... (similar logic for other tasks)
        else:
            if self.debug:
                self.get_logger().info('\nNO VALID VRX TASK DETECTED!')
            self.destroy_node()

    def launch_task(self, launch_path):
        if self.debug:
            print('start run launch file')
            # Print informative messages based on launched task
            # ...

        ld = LaunchDescription()

        # 添加一个 Node，这个 Node 会执行 launch 文件
        node = Node(
            package='launch_ros',
            executable='launch',
            arguments=['--path', launch_path],
            output='screen'
        )
        ld.add_action(node)

    # 返回 launch 描述
        return ld
        # Implement your ROS2 launch mechanism here (e.g., using launch_ros.actions)
        # This code depends on your chosen launch system for ROS2
        # ...

        

    def destroy(self):
        self.task_sub.destroy()
        super().destroy_node()

def wait_for_message(node ,topic_type, topic): 
    class _vfm(object):
        def __init__(self) -> None:
            self.msg = None
            
        def cb(self, msg):
            self.msg = msg

    vfm = _vfm()
    subscription = node.create_subscription(topic_type,topic,vfm.cb,1)
    while rclpy.ok():
        if vfm.msg != None: return vfm.msg
        rclpy.spin_once(node)
        time.sleep(0.001)
    # unsubcription
    subscription.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = VrxTaskManager()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()



"""
def config_callback(config, level):
    return config

################################################################################

if __name__ == '__main__':
    rospy.init_node('singaboat_task_manager', anonymous = True)

    # Dynamic reconfigure server
    dyn_reconf_srv = Server(TaskManagerConfig, config_callback)

    # Print team details
    if dyn_reconf_srv.config['debug']:
        print(info)

    # Get path to singaboat_vrx ROS package
    rospack = rospkg.RosPack()
    pkg_path = rospack.get_path('singaboat_vrx')

    # Launch task-specific launch file
    uuid = roslaunch.rlutil.get_or_generate_uuid(None, False)
    roslaunch.configure_logging(uuid)
    if dyn_reconf_srv.config['debug']:
        print('\nWAITING FOR A VALID VRX TASK...')
    task_msg = rospy.wait_for_message('/vrx/task/info', Task)
    if task_msg.name == 'station_keeping':
        launch = roslaunch.parent.ROSLaunchParent(uuid, [pkg_path + dyn_reconf_srv.config['task_1_launch_path']])
        if dyn_reconf_srv.config['debug']:
            print()
            print('DETECTED VRX TASK: STATION-KEEPING')
            print()
            print('LAUNCHING SOLUTION FOR STATION-KEEPING TASK...')
            print()
        launch.start()
    elif task_msg.name == 'wayfinding':
        launch = roslaunch.parent.ROSLaunchParent(uuid, [pkg_path + dyn_reconf_srv.config['task_2_launch_path']])
        if dyn_reconf_srv.config['debug']:
            print()
            print('DETECTED VRX TASK: WAYFINDING')
            print()
            print('LAUNCHING SOLUTION FOR WAYFINDING TASK...')
            print()
        launch.start()
    elif task_msg.name == 'perception':
        launch = roslaunch.parent.ROSLaunchParent(uuid, [pkg_path + dyn_reconf_srv.config['task_3_launch_path']])
        if dyn_reconf_srv.config['debug']:
            print()
            print('DETECTED VRX TASK: SCENE PERCEPTION')
            print()
            print('LAUNCHING SOLUTION FOR SCENE PERCEPTION TASK...')
            print()
        launch.start()
    elif task_msg.name == 'wildlife':
        launch = roslaunch.parent.ROSLaunchParent(uuid, [pkg_path + dyn_reconf_srv.config['task_4_launch_path']])
        if dyn_reconf_srv.config['debug']:
            print()
            print('DETECTED VRX TASK: SEMANTIC NAVIGATION')
            print()
            print('LAUNCHING SOLUTION FOR SEMANTIC NAVIGATION TASK...')
            print()
        launch.start()
    elif task_msg.name == 'gymkhana':
        launch = roslaunch.parent.ROSLaunchParent(uuid, [pkg_path + dyn_reconf_srv.config['task_5_launch_path']])
        if dyn_reconf_srv.config['debug']:
            print()
            print('DETECTED VRX TASK: GYMKHANA CHALLENGE')
            print()
            print('LAUNCHING SOLUTION FOR GYMKHANA CHALLENGE TASK...')
            print()
        launch.start()
    elif task_msg.name == 'scan_dock_deliver':
        launch = roslaunch.parent.ROSLaunchParent(uuid, [pkg_path + dyn_reconf_srv.config['task_6_launch_path']])
        if dyn_reconf_srv.config['debug']:
            print()
            print('DETECTED VRX TASK: SCAN-DOCK-DELIVER')
            print()
            print('LAUNCHING SOLUTION FOR SCAN-DOCK-DELIVER TASK...')
            print()
        launch.start()
    else:
        if dyn_reconf_srv.config['debug']:
            print()
            print('NO VALID VRX TASK DETECTED!')
            print()
        rospy.signal_shutdown('NO VALID VRX TASK DETECTED!')

    try:
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
"""


    ##########################################################################
    ##########################################################################
    ##########################################################################
