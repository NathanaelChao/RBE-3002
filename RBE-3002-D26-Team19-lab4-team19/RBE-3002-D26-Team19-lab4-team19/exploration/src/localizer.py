#!/usr/bin/env python3


# Localization cycle
# Send request for initial pose
# Tell robot to spin until covariance is low and stop when its done
# Handle point published (/clicked_point or whatever)

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from tf2_ros.transform_listener import TransformListener
from tf2_ros.buffer import Buffer
from rclpy.qos import QoSProfile, HistoryPolicy, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, PointStamped, TwistStamped
from nav_msgs.srv import GetPlan
from nav_msgs.msg import Path
from std_srvs.srv import Empty
from geometry_msgs.msg import PoseWithCovarianceStamped
import numpy as np
from nav_msgs.msg import OccupancyGrid, MapMetaData, Path


class Localizer(Node):
    def __init__(self):
        super().__init__('localizer')
        tlocqos = QoSProfile(
            history = HistoryPolicy.KEEP_LAST, 
            depth = 20,
            durability = DurabilityPolicy.TRANSIENT_LOCAL,
            reliability = ReliabilityPolicy.RELIABLE
        )

        nodurqos = QoSProfile(
            history = HistoryPolicy.KEEP_LAST, 
            depth = 20,
            reliability = ReliabilityPolicy.RELIABLE
        )


        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.cb_group = ReentrantCallbackGroup()

        self.plan_client = self.create_client(GetPlan, 'request_plan',callback_group=self.cb_group)
        while not self.plan_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('plan client not available, waiting again...')
        self.get_plan_request = GetPlan.Request()
        self.path_publisher = self.create_publisher(Path, '/nav_path', 10)
        # self.subscription = self.create_subscription(
        #     PoseStamped,
        #     '/move_base_simple/goal',
        #     self.goal_request,
        #     10,
        #     callback_group=self.cb_group)

        self.amcl_client = self.create_client(Empty, "reinitialize_global_localization", callback_group=self.cb_group)
        while not self.amcl_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('amcl client not available, waiting again...')
        self.no_motion_client = self.create_client(Empty, "request_nomotion_update", callback_group=self.cb_group)
        while not self.no_motion_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('no motion client not available, waiting again...')

        self.sub_pose_amcl = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.handle_pose, 10, callback_group=self.cb_group)
        self.sub_clicked_point = self.create_subscription(PointStamped, '/clicked_point', self.clicked_point, nodurqos, callback_group=self.cb_group)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map/safe', self.map_callback, tlocqos, callback_group=self.cb_group)

        self.pub_cmd_vel = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        
        self.pose = PoseStamped()
        self.pose.header.frame_id = "map"

        self.cov = None
        self.localized = False


        self.reinit_loc()







    def handle_pose(self, pose: PoseWithCovarianceStamped): 
        
        self.cov = np.array(pose.pose.covariance.data)
        row1 = [self.cov[0], self.cov[1]]
        row2 = [self.cov[6], self.cov[7]]
        self.cov = np.array([row1, row2])
        mean = np.mean(self.cov)
        print(mean)

        self.localized = mean < 0.01

        if not self.localized: 
            msg_cmd_vel = TwistStamped()

            msg_cmd_vel.header.stamp = self.get_clock().now().to_msg()
            msg_cmd_vel.header.frame_id = "base_link"

            # Linear velocity
            msg_cmd_vel.twist.linear.x = 0.0
            msg_cmd_vel.twist.linear.y = 0.0
            msg_cmd_vel.twist.linear.z = 0.0

            # Angular velocity
            msg_cmd_vel.twist.angular.x = 0.0
            msg_cmd_vel.twist.angular.y = 0.0
            msg_cmd_vel.twist.angular.z = 0.25
            # Send command            
            self.pub_cmd_vel.publish(msg_cmd_vel)
            print('localizing')
        else: 
            self.get_logger().info('localized click point ')


         
        self.pose.header.stamp = self.get_clock().now().to_msg()
        self.pose.pose.position.x = pose.pose.pose.position.x
        self.pose.pose.position.y = pose.pose.pose.position.y

        # print(self.pose)
        # self.reinit_loc()


    
    def clicked_point(self, goal: PointStamped): 
        if self.localized:     
            print(self.pose, goal)


            #get robots pose in map frame
            goal_pose = PoseStamped()
            goal_pose.header.frame_id = 'base_link'
            goal_pose.header.stamp = self.get_clock().now().to_msg()
            goal_pose.pose.position.x = goal.point.x
            goal_pose.pose.position.y = goal.point.y

            self.goal_request(goal=goal_pose)
        else:  
            msg_cmd_vel = TwistStamped()

            msg_cmd_vel.header.stamp = self.get_clock().now().to_msg()
            msg_cmd_vel.header.frame_id = "base_link"

            # Linear velocity
            msg_cmd_vel.twist.linear.x = 0.0
            msg_cmd_vel.twist.linear.y = 0.0
            msg_cmd_vel.twist.linear.z = 0.0

            # Angular velocity
            msg_cmd_vel.twist.angular.x = 0.0
            msg_cmd_vel.twist.angular.y = 0.0
            msg_cmd_vel.twist.angular.z = 0.25
            # Send command    
            self.pub_cmd_vel.publish(msg_cmd_vel)



    def map_callback(self, map: OccupancyGrid): 
        pass


        



    def reinit_loc(self):
        request = Empty.Request()
        
        future = self.amcl_client.call_async(request)
        future.add_done_callback(self.reinit_done)
    


    def reinit_done(self, response: Empty.Response): 
        print('re localized ')









    # Clicked Point Navigation Functions
    def goal_request(self, goal):

        #get robots pose in map frame
        start_pose = PoseStamped()
        start_pose.header.frame_id = 'base_link'
        start_pose.header.stamp = self.get_clock().now().to_msg()
        start_pose.pose.position.x = self.pose.pose.position.x
        start_pose.pose.position.y = self.pose.pose.position.y
        self.get_plan_request.start = start_pose
        self.get_plan_request.goal = goal

        self.get_logger().info("starting service")

        future = self.plan_client.call_async(self.get_plan_request)

        future.add_done_callback(self.publish_path)  # ← non-blocking
        self.get_logger().info("ending callback")

    def publish_path(self, future):
        print('herre')
        self.path_publisher.publish(future.result().plan)
        # future.add_done_callback(self.path_response_cb)

    def path_response_cb(self, future): 
        try: 
            response = future.result()
            self.get_logger().info(f'\n\n\n the response plan is : {response.plan} \n\n\n\n')
        except Exception as e: 
            self.get_logger().info(f'womp womp: {e}')

    # AMCL service related functions
    

def main(args=None):
    rclpy.init(args=args)

    node = Localizer()
    executor = MultiThreadedExecutor(num_threads=20)

    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        # pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()