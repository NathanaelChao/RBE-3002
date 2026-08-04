#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TwistStamped, PoseStamped, Point
from scipy.spatial.transform import Rotation 
from tf2_ros.transform_listener import TransformListener
from tf2_ros.buffer import Buffer
import tf2_geometry_msgs
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import math
import time
from rclpy.parameter_event_handler import ParameterEventHandler
# TODO: import the chosen callback group type from rclpy.executors
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import math
from rclpy.parameter_event_handler import ParameterEventHandler
from pathlib import Path as pathlib
from nav_msgs.msg import Path
import re
import os
# from rclpy import time 


class Controller(Node):
    def __init__(self):
        # TODO: create a callback group for the '/odom', '/move_base_simple/goal '/nav_path' subscriptions
            # visit ths page of the ROS 2 docs for guidance:
            # https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html#callback-groups
        self.cb_group = ReentrantCallbackGroup()
        # TODO: Initialize node, name it 'controller'
        super().__init__('controller')

        self.cb_group = ReentrantCallbackGroup () # allow for multiple things at once
        # TODO: Subscribe to the '/odom' topic, call self.update.odometry when messages are published to that topic
        self.sub_odom = self.create_subscription(Odometry, '/odom', 
                                                 self.update_odometry, 10, callback_group=self.cb_group)
        # TODO: Subscribe to the '/nav_path' topic that contains Path messages published by the path_generator node
        self.sub_nav_path = self.create_subscription(Path, '/nav_path', 
                                                 self.handle_path, 10, callback_group=self.cb_group)
        # TODO: Subscribe to the '/move_base_simple/goal' topic that contains PoseStamped messages published by RVIZ 
        self.sub_move_base_simple = self.create_subscription(PoseStamped, '/move_base_simple/goal', 
                                                 self.go_to, 10, callback_group=self.cb_group)
        # TODO: Publish TwistStamped messages to the '/cmd_vel' topic.
        self.pub_cmd_vel = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        self.pub_path = self.create_publisher(Path, '/nav_path', 10)
        self.robot_point = self.create_publisher(Point, '/robot_point', 10)


        # TODO: create a callback group for the '/odom', '/move_base_simple/goal '/nav_path' subscriptions
            # visit ths page of the ROS 2 docs for guidance:
            # https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html#callback-groups

        self.px = 0.
        self.py = 0.
        self.pth = 0.
        self.initx = 0.
        self.inity = 0.
        self.goalx = 0.
        self.goaly = 0.
        self.goalth = 0.

        self.rate = self.create_rate(100)

        # TODO create a transform listener + TF buffer
            # https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Listener-Py.html

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # This lets you use the command 
        # MSG_IN_NEW_FRAME = self._tf_buffer.transform(MSG_TO_BE_TRANSFORMED,NEW_FRAME, rclpy.duration.Duration(seconds=1))
        # that I found helpful

        self.declare_parameter('function', "")
        self.declare_parameter("lin_vel", 5.0)
        self.declare_parameter("ang_vel", 5.0)
        self.declare_parameter("goal_dist", 1.0)
        self.declare_parameter("goal_ang", math.pi/2)

        self.handler = ParameterEventHandler(self)

        self.callback_handle = self.handler.add_parameter_callback(
        parameter_name="function",
        node_name="controller",
        callback=self.input_cb,
        )


        self.drive_bool = False
        self.rot_bool = False
        self.lin_vel = 0.0
        self.ang_vel = 0.0
        self.goal_dist = 0.0
        self.goal_ang = 0.0




    def input_cb(self, p):
        funct = self.get_parameter('function').value
        lin_vel = self.get_parameter('lin_vel').value
        ang_vel = self.get_parameter('ang_vel').value
        goal_dist = self.get_parameter('goal_dist').value
        goal_ang = self.get_parameter('goal_ang').value

        # print('test')
        if funct == 'drive': 
            self.drive(goal_dist, lin_vel)
            # print('drive')
            # self.drive_bool = True
            # self.goal_dist = goal_dist
            # self.lin_vel = lin_vel
        if funct == 'rotate': 
            self.rotate(goal_ang, ang_vel)
        if funct == 'go_to': 
            print('go_to')
        if funct == 'add_path': 
            self.add_path()
        if funct == 'smooth_drive':
            self.smooth_drive(goal_dist, 0)


    def add_path(self):
        path = (Path())
        # print(test)
        file_path = os.path.join(pathlib.home(), 'path.txt')
        try:
            # Try to open the file for reading
            with open(file_path, 'r') as f:
                for line in f:
                    # You often want to remove the trailing newline character
                    pose = (PoseStamped())
                    # print(pose)

                    coords = (re.split(r'[, ]+', line.strip()))
                    try: 
                        coords = [float(coord) for coord in coords]
                        # print(coords)
                        pose.pose.position.x = coords[0]
                        pose.pose.position.y = coords[1]
                        pose.pose.position.z = coords[2]
                        pose.pose.orientation.x = coords[3]
                        pose.pose.orientation.y = coords[4]
                        pose.pose.orientation.z = coords[5]
                        pose.pose.orientation.w = coords[6]

                        path.poses.append(pose)
                    except Exception as e: 
                        print(e)
                        continue
        except FileNotFoundError:
            # If the file doesn't exist, create it by opening in write mode ('w')
            print(f"File '{file_path}' not found. Creating a new file.")
            with open(file_path, 'w') as f:
                f.write("This is newly created content.")
                print(f"File '{file_path}' created and written to.")


        # print(path)
        # self.get_logger().info(f'{path}')
        self.pub_path.publish( path )

        self.get_logger().info(f'Add path works')


    def update_odometry(self, msg: Odometry):
        '''
        A callback that updates the current pose of the robot
        :param msg [Odometry] the current odometry information
        '''


        self.px = msg.pose.pose.position.x
        self.py = msg.pose.pose.position.y
        # print(msg)
        quat = msg.pose.pose.orientation
        (roll , pitch , yaw) = Rotation.from_quat([ quat.x, quat.y, quat.z, quat.w]).as_euler('xyz')
        self.pth = yaw


        robot_point = Point()
        robot_point.x = self.px
        robot_point.y = self.py
        robot_point.z = 0.0
        self.robot_point.publish(robot_point)



    def send_speed(self, linear_speed: float, angular_speed: float): 
        '''
        Sends speed to the /cmd_vel topic, which runs the turtlebot motors.
        :param linear_speed  [float] [m/s]   The forward linear speed.
        :param angular_speed [float] [rad/s] The angular speed for rotating around the body center.
        '''
        msg_cmd_vel = TwistStamped()
        msg_cmd_vel.twist.linear.x = linear_speed
        msg_cmd_vel.twist.linear.y = 0.0
        msg_cmd_vel.twist.linear.z = 0.0
        msg_cmd_vel.twist.angular.x = 0.0
        msg_cmd_vel.twist.angular.y = 0.0
        msg_cmd_vel.twist.angular.z = angular_speed
        # TODO: publish the message, 
        # hint: remember what message type the topic '/cmd_vel' expects

        # Create twist message
        msg_cmd_vel = TwistStamped()

        msg_cmd_vel.header.stamp = self.get_clock().now().to_msg()
        msg_cmd_vel.header.frame_id = "base_link"

        # Linear velocity
        msg_cmd_vel.twist.linear.x = float(linear_speed)
        msg_cmd_vel.twist.linear.y = 0.0
        msg_cmd_vel.twist.linear.z = 0.0

        # Angular velocity
        msg_cmd_vel.twist.angular.x = 0.0
        msg_cmd_vel.twist.angular.y = 0.0
        msg_cmd_vel.twist.angular.z = float(angular_speed)
        # Send command
        self.pub_cmd_vel.publish( msg_cmd_vel )
    

    def drive(self, distance: float, linear_speed: float):
        '''
        Drives the robot in a straight line.
        :param distance     [float] [m]   The distance to cover.
        :param linear_speed [float] [m/s] The forward linear speed.
        '''
        if not self.drive_bool: 
            self.initx = self.px
            self.inity = self.py
        # print('test')
        error = math.sqrt((self.px - self.initx)**2 + (self.py - self.inity)**2)
        if (distance < 0 and linear_speed > 0) or (distance > 0 and linear_speed < 0): 
            print('opposing directions please change')
            linear_speed = -linear_speed
        while error < distance: 
            error = math.sqrt((self.py - self.inity)**2 + (self.px - self.initx)**2)
            print(distance, error)
            time.sleep(.01)
            self.send_speed(linear_speed, 0)
            
        self.send_speed(0, 0)
        print("Done")        

    def rotate(self, angle: float, angular_speed: float):
        '''
        Rotates the robot around the body center by the given angle.
        :param angle         [float] [rad]   The distance to cover.
        :param angular_speed [float] [rad/s] The angular speed.
        '''

        if angle > math.pi or angle < -math.pi: 
            angle = angle%math.pi
        if (angle-self.pth < 0 and angular_speed > 0) or (angle-self.pth > 0 and angular_speed < 0): 
            print('opposing directions please change')
            angular_speed = -angular_speed
            # self.rot_bool = False
        error = angle - self.pth
        while abs(error) > 0.04: 
            print(angle, self.pth, error)
            error = angle - self.pth
            self.send_speed(0, angular_speed)
            time.sleep(.0001)
        self.send_speed(0, 0)
        print("Done")
    

    def go_to(self, msg: PoseStamped):
        '''
        Uses rotate() and drive() to get to a specific pose.
        :param msg [PoseStamped] The target or "goal" pose.
        '''
        # Note, what frame is the pose in? What frame is your x/y robot position in?

        msg.header.frame_id =  'map'
        msg.header.stamp = self.get_clock().now()
        transformed_pose = self.tf_buffer.transform(msg, "odom")
        

        goalx = transformed_pose.pose.position.x 
        goaly = transformed_pose.pose.position.y 

        self.goal_dist = math.sqrt((goalx-self.px)**2 + (goaly-self.py)**2)
        self.lin_vel = 5.

        self.goal_ang = math.atan2(goaly-self.py, goalx-self.px) 
        self.ang_vel = 1

        print('going to location')
        self.rotate(self.goal_ang, self.ang_vel)
        self.drive(self.goal_dist, self.lin_vel)




        

     
    
    def handle_path(self, path:Path):
        '''
        A callback function that handles iterating through a path.
        :param path [Path] The path that the robot will drive.
        '''

        self.get_logger().info("Received new path! ")
        for pose in path.poses: 
            self.go_to(pose)
        self.get_logger().info("Done! ")

    def smooth_drive(self, distance: float, linear_speed: float):
        '''
        Smoothly drives the robot in a straight line by regulating its speed.
        :param distance     [float] [m]   The distance to cover.
        :param linear_speed [float] [m/s] The maximum forward linear speed.
        '''
        # EXTRA CREDIT
        kp = 0.9
        if not self.drive_bool: 
            self.initx = self.px
            self.inity = self.py
        error = math.sqrt((self.px - self.initx)**2 + (self.py - self.inity)**2)
        if (distance < 0 and linear_speed > 0) or (distance > 0 and linear_speed < 0): 
            print('opposing directions please change')
            linear_speed = -linear_speed
        while error < distance: 
            error = math.sqrt((self.py - self.inity)**2 + (self.px - self.initx)**2)
            amount_left = distance - error
            time.sleep(.01)
            self.send_speed(kp * amount_left, 0)     
        self.send_speed(0, 0)
    
def main(args=None):
    rclpy.init(args=args)
    # TODO: add node, should also be looking at executors...
    controller = Controller()
    executor = MultiThreadedExecutor(num_threads=20)
    executor.add_node(controller)
    try:
        # TODO: spin the executor
        executor.spin()
    except KeyboardInterrupt: # when 'ctrl + C' is pressed
        executor.shutdown()
        controller.destroy_node()
        rclpy.shutdown()
    # TODO: shutdown() and destroy_node()


    executor.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()