#!/usr/bin/env python3

import rclpy
from rclpy.node import Node, Publisher
from typing import List, Tuple
import numpy as np

from nav_msgs.msg import OccupancyGrid, MapMetaData, Path
from nav_msgs.srv import GetPlan
from geometry_msgs.msg import Point, PoseStamped, PointStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from tf2_ros.transform_listener import TransformListener
from tf2_ros.buffer import Buffer

from rclpy.qos import QoSProfile, HistoryPolicy, DurabilityPolicy, ReliabilityPolicy
from scipy.spatial.transform import Rotation 
import math
from std_msgs.msg import Bool
from  nav_msgs.msg import OccupancyGrid, Path, MapMetaData, GridCells
import time 
from slam_toolbox.srv import SaveMap
from functools import partial


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer')
        self.busy = False
        self.last_goal = None

        tlocqos = QoSProfile(
            history = HistoryPolicy.KEEP_LAST, 
            depth = 20,
            durability = DurabilityPolicy.TRANSIENT_LOCAL,
            reliability = ReliabilityPolicy.RELIABLE
        )
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        
        self.cb_group = ReentrantCallbackGroup()
        self.map_sub = self.create_subscription(OccupancyGrid, '/map/safe', self.map_callback, tlocqos, callback_group=self.cb_group)
        # Exploration takes place of dummy planner
        self.cli = self.create_client(GetPlan, 'request_plan', callback_group=self.cb_group)
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.req = GetPlan.Request()
        self.publisher_ = self.create_publisher(Path, '/nav_path', 10)
        #self.final_path_publisher = self.create_publisher(Path, '/nav_path', 10)
        self.subscription = self.create_subscription(PoseStamped, '/move_base_simple/goal', self.send_request, 10, callback_group=self.cb_group)
        self.path_done_sub = self.create_subscription(Bool, '/path_done', self.path_done_callback, 10, callback_group= self.cb_group)

        self.pub_rviz_frontiers = self.create_publisher(GridCells, '/frontiers', 10)
        self.pub_rviz_cluster_center = self.create_publisher(GridCells, '/cluster_center', 10)
        self.sub_start = self.create_subscription(PoseStamped, '/robot_start', self.update_point, 10, callback_group= self.cb_group)
        self.pub_stop = self.create_publisher(Bool, '/stop', 10)
        
        self.pub_back_up = self.create_publisher(Bool, '/back_up', 10)

        # self.sub_busy = self.create_subscription(Bool, '/busy_update', self.busy_update, 10, callback_group = self.cb_group)
        timer_period = 10
        self.timer = self.create_timer(timer_period, self.timer_callback)


        self.robot_point = (0,0)
        self. bad_frontiers = set()
        self.map_data = None
        self.map = None

        self.visited = []
        self.start_bool = True
        self.go_home = False
        self.am_returned = 0 

        self.start_pose = None

        self.curr_cluster_loc = None
        self.start_grid_pose = (0,0)

        self.save_cli = self.create_client(SaveMap, '/slam_toolbox/save_map')
        while not self.save_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        

    def timer_callback(self): 
        self.get_logger().info('timer callback')

        self.busy = False
    
    def save_map(self, map_name):
        request = SaveMap.Request()
        request.name.data = map_name
        
        future = self.save_cli.call_async(request)
        future.add_done_callback(partial(self.callback_save_map, map_name=map_name))

    def callback_save_map(self, future, map_name):
        try:
            response = future.result()
            self.get_logger().info(f'Map {map_name} saved successfully: {response.result}')
        except Exception as e:
            self.get_logger().error(f'Service call failed: {e}')


    def busy_update(self, msg: Bool):
        if msg: 
            self.busy = False 


    def draw(self, coords: List[tuple[int, int]], publisher: Publisher):
        """ 
        Sends coordinates to publish as a GridCells to be displayed in RVIZ
        :param 
        """
        cells = GridCells()
        if not self.map_data: 
            return -1
        cells.cell_width = self.map_data.resolution
        cells.cell_height = self.map_data.resolution
        cells.header.stamp = self.get_clock().now().to_msg()
        cells.header.frame_id = 'map'
        # Add all values to the message
        for index in coords:
            p = self.grid_to_world(self.map_data,index[:2])  
            cells.cells.append(p)
        publisher.publish(cells)
    
    def world_to_grid(self, mapdata: MapMetaData, wp: PoseStamped) -> tuple[int, int]:
        """
        Transforms a world coordinate into a cell coordinate in the occupancy grid.
        :param mapdata [MapMetaData] The map information.
        :param wp      [Point]         The world coordinate.
        :return        [(int,int)]     The cell position as a tuple.
        """
        # INDIVIDUAL
        res = mapdata.resolution
        origin = mapdata.origin.position
        quat = mapdata.origin.orientation
        (roll , pitch , yaw) = Rotation.from_quat([ quat.x, quat.y, quat.z, quat.w]).as_euler('xyz')
        angle = yaw

        x_origin_diff = (wp.pose.position.x - origin.x)
        y_origin_diff = (wp.pose.position.y - origin.y)

        x_map = (x_origin_diff * math.cos(angle) + y_origin_diff * math.sin(angle))/res
        y_map = (y_origin_diff * math.cos(angle) - x_origin_diff * math.sin(angle))/res
        
        x_map = round(x_map)
        y_map = round(y_map)

        return (int(x_map), int(y_map))


    @staticmethod
    def grid_to_world(mapdata: MapMetaData, p: tuple[int, int]) -> Point:
        """
        Transforms a cell coordinate in the occupancy grid into a world coordinate.
        :param mapdata [MapMetaData] The map information.
        :param p [(int, int)] The cell coordinate.
        :return [Point] The position in the world.
        """
        # Get all map data
        res = mapdata.resolution
        origin = mapdata.origin.position
        quat = mapdata.origin.orientation
        (roll , pitch , yaw) = Rotation.from_quat([ quat.x, quat.y, quat.z, quat.w]).as_euler('xyz')
        angle = yaw

        # Find point on map, rotate, then add origin to localize
        x_map = (p[0] * res)
        y_map = (p[1] * res)

        x_rotated = x_map * math.cos(angle) - y_map * math.sin(angle)
        y_rotated = x_map * math.sin(angle) + y_map * math.cos(angle)

        x_world = x_rotated + origin.x
        y_world = y_rotated + origin.y

        # Create point to return
        world_point = Point()
        world_point.x = x_world
        world_point.y = y_world
        world_point.z = 0.0

        return world_point

    # Split into helpers
    def map_callback(self, msg: OccupancyGrid):
        """ 
        Take the input map, find frontiers, and sends the best frontier to explore
        :param msg [OccupancyGrid] A safe map to find frontiers on, usually from the path planner
        """
        

        # Convert the safe map to a readable list to find frontiers
        values = list(msg.data)
        map_data = msg.info
        self.map_data = map_data
        self.map = values
        
        # Finds frontiers and verifies there are frontiers


        two_dimensional_frontiers = self.find_two_dimensional_frontiers(values, map_data)
        if len(two_dimensional_frontiers) == 0:
            self.go_home = True
            self.get_logger().info("No pesky frontiers left")


    
                
            
        if self.curr_cluster_loc is not None:
            curr_value = self.get_cell_value(self.curr_cluster_loc)    
            if curr_value >= 80 and not self.go_home: 
                self.get_logger().info('in a wall')
                self.busy = False
                if self.curr_cluster_loc is not None:
                    self.bad_frontiers.add(self.curr_cluster_loc)
                self.curr_cluster_loc = None

        
        if self.busy: 
            return
        
        # Find clusters for each frontier
        clusters = {}
        cluster_i = 0 
        while len(two_dimensional_frontiers) > 0:
            clusters[cluster_i] = []
            cluster = clusters[cluster_i]
            cluster_neighbors = []

            cluster.append(two_dimensional_frontiers[0])
            two_dimensional_frontiers = two_dimensional_frontiers[1:]
            cluster_neighbors.extend(self.neighbors_of_8(cluster[0]))
            self.add_to_cluster(cluster, cluster_neighbors, two_dimensional_frontiers)
            cluster_i+=1

        max_h = 0 
        cluster_loc = None

        # For every cluster, find the point that represents that cluster and isolate the best one
        for c in clusters: 
            cluster = np.array(clusters[c])
            cluster_len = len(cluster)
            # cluster_center = (int(np.mean(cluster.T[0])), int(np.mean(cluster.T[1])))
            cluster_center = tuple(cluster[int(cluster_len/2)])
            while self.get_cell_value(cluster_center) < 0: 
                # self.get_logger().info(f'goal in obstacle. fetching neighbors instead')
                neighbors = self.neighbors_of_8(cluster_center)
                for n in neighbors: 
                    if self.get_cell_value(n) >= 0: 
                        cluster_center = n
                        # self.get_logger().info(f'found valid neighbor {n} with value {self.get_cell_value(n)}')
                        break

            dist = np.sqrt((cluster_center[0] - self.robot_point[0])**2 + (cluster_center[1] - self.robot_point[1])**2)
            # h = cluster_len / dist**3
            # self.get_logger().info(f"{dist}")

            h = 1/dist**2
            # h = cluster_len
            # h = cluster_len - dist
            # self.get_logger().info(f'loc: {cluster_center}, h: {h}, robotpnt: {self.robot_point}')

            if  h > max_h: 
                max_h = h
                cluster_loc = cluster_center

                self.visited.append(cluster_center)
            if cluster_loc is None: 
                cluster_loc = cluster_center

        if self.go_home: 
            start = self.world_to_grid(self.map_data, self.start_pose)
            self.set_cell_value(start, 0)
            cluster_loc = start

        self.curr_cluster_loc = cluster_loc
        

        
        # Create a goal of the cluster, draw the frontiers and goal, send the goal as a request
        goal = PoseStamped()
        goal.header.frame_id = 'base_link'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(cluster_loc[0])
        goal.pose.position.y = float(cluster_loc[1])
        goal.pose.position.z = 1.0
        
        self.last_goal = cluster_loc
        draw = []
        for c in clusters.values(): 
            draw.extend(c)            
        self.draw(draw, self.pub_rviz_frontiers)
        self.draw([cluster_loc], self.pub_rviz_cluster_center)
    
        self.send_request(goal)

    def get_cell_value(self, p: tuple[int, int]) -> int:
        """
        Gets the cell value for given grid coordinates
        :param p [tuple[int, int]] The point of interest
        :return [int] The value at that point
        """
        if self.map is None:
            return -1
        if p is None: 
            return 200
        x, y = p
        width = self.map_data.width
        height = self.map_data.height
        return self.map[x+ y*width]

    def set_cell_value(self, p: tuple[int, int], value: int) -> int:
        # takes in grid coordinates
        if self.map is None:
            return -1
        x, y = p
        width = self.map_data.width
        height = self.map_data.height
        self.map[x+ y*width] = value

    
    def add_to_cluster(
            self, 
            cluster: List[tuple[int, int]], 
            neighbors: List[tuple[int, int]], 
            frontiers2D: List[tuple[int, int]]): 
        """
        Recursively add all neighbors of a point to a given cluster
        :param cluster [List[tuple[int, int]]] The given cluster of frontier points
        :param neighbors [List[tuple[int, int]]] The neighbors of the point of interest
        :param frontiers2D [List[tuple[int, int]]] The frontier points
        """
        neighbors = list(set(neighbors))
        for pnt in neighbors: 
            if pnt in frontiers2D and pnt not in cluster: 
                cluster.append(pnt)
                frontiers2D.remove(pnt)
                neighbors.extend(self.neighbors_of_8(pnt))
                self.add_to_cluster(cluster, neighbors, frontiers2D)
    
    def update_point(self, msg: PoseStamped):
         
        """
        Gets start_pose point and saves input point as robot_point
        """

        # self.robot_point = (msg.pose.position.x, msg.pose.position.y)
        if self.map_data is not None: 
            self.robot_point = self.world_to_grid(self.map_data, msg)

        
        if self.start_pose is None:
            self.get_logger().info("Moving to Start")
            self.start_bool = False
            self.start_pose = msg
            self.start_pose.pose.position.z = 0.0

        


    def neighbors_of_8(self, p: tuple[int, int]) -> list[tuple[int, int]]:
        """
        Returns the 8-neighbors cells of (x,y) in the occupancy grid.
        :param p [(int, int)] The coordinate in the grid.
        :return [[(int,int)]] A list of neighboring points
        """
        x,y = p
        left = (x-1, y)
        right = (x+1, y)
        top = (x, y+1)
        bottom = (x, y-1)
        tl = (x-1, y+1)
        tr = (x+1, y+1)
        bl = (x-1, y-1)
        br = (x+1, y-1)
        neighbors = [left, right, top, bottom, tl, tr, bl, br]
        ndirs = {
            left:0, 
            right:1, 
            top:2, 
            bottom:3, 
            tl:4, 
            tr:5, 
            bl:6, 
            br:7, 
        }
        return neighbors
    
    def safe_neighbors_of_8(self, p: tuple[int, int]) -> list[tuple[int, int]]:
        """
        Returns the safe 8-neighbors cells of (x,y) in the occupancy grid.
        :param p [(int, int)] The coordinate in the grid.
        :return [[(int,int)]] A list of safe neighboring points
        """
        neighbors = self.neighbors_of_8(p)
        safe = []
        for neighbor in neighbors:
            if self.get_cell_value(neighbor) <= 25 and self.get_cell_value(neighbor) >= 0:
                safe.append(neighbor)
        return safe

    def one2two_dim(self, p: int, map_data: MapMetaData) -> tuple[int, int]: 
        """ 
        Converts a point to its 2 dimensional point 
        :param p [int] The point of interest
        :param map_data [MapMetaData] The data of the given map
        :return [tuple[int, int]] The 2-Dimensional point of interest
        """
        x = p%map_data.width
        y = int((p-x) / map_data.width)
        return (x, y)

    def identify_frontiers(self, map_values: list[int], map_data: MapMetaData) -> list[int]:
        """
        Identifies frontier values
        :param map_values [list[int]] The map values, with 0 being free and 100 being occupied
        :param map_data [MapMetaData] The data of the given map
        :return [list[int]] List of one-dimensional frontiers
        """
        width = map_data.width
        height = map_data.height
        frontier_locations = []
        for y in range(1, height - 1):
            for x in range(1, width -1):
                i = y * width + x
                # If not a free space then skip
                if map_values[i] < 0:
                    continue
                if self.get_cell_value((x, y)) > 90: 
                    continue
                # If no unknown neighbors then skip
                has_unknown_neighbor = False
                for ny in range(y - 1, y+ 2):
                    for nx in range(x - 1, x + 2):
                        if nx == x and ny == y:
                            continue
                        ni =ny * width + nx
                        # if map_values[ni] > 90:
                        #     continue
                        if map_values[ni] == -1:
                            has_unknown_neighbor = True
                            break
                    if has_unknown_neighbor:
                        frontier_locations.append(i)
        return frontier_locations

    def find_two_dimensional_frontiers(self, map_values: list[int], map_data: MapMetaData) -> list[tuple[int, int]]:
        """
        Finds two dimensional frontier locations
        :param map_values [list[int]] The map values, with 0 being free and 100 being occupied
        :param map_data [MapMetaData] The data of the given map
        :return [list[tuple[int, int]]] List of two-dimensional frontiers
        """
        one_dimensional_frontiers = self.identify_frontiers(map_values, map_data)
        two_dimensional_frontiers = []
        for frontier in one_dimensional_frontiers: 
            pt = self.one2two_dim(frontier, map_data)
            if pt not in self.bad_frontiers:
                two_dimensional_frontiers.append(pt)
        return two_dimensional_frontiers


    # All of the imported dummy planning items

    def send_request(self, goal):
        #get robots pose in map frame
        start_pose = PoseStamped()
        start_pose.header.frame_id = 'base_link'
        start_pose.header.stamp = goal.header.stamp

        self.req.start = start_pose
        self.req.goal = goal

        future = self.cli.call_async(self.req)

        # self.get_logger().info(f"'{future.done()}'")

        
        future.add_done_callback(self.publish)  # ← non-blocking

    def publish(self, future):
        try:
            response = future.result()
            plan = response.plan

            if len(plan.poses) == 0:
                if self.last_goal is not None:
                    self.get_logger().info("bad frontier")
                    # self.get_logger().info(f"{self.get_cell_value(self.robot_point)}")

                    self.bad_frontiers.add(self.last_goal)
                    self.busy = False
                    if self.get_cell_value(self.robot_point) > 95 or self.get_cell_value(self.robot_point) < 0: 
                        msg = Bool()
                        msg.data = True
                        self.pub_back_up.publish(msg)
                return
            # if not self.busy:
            self.busy = True
            self.publisher_.publish(plan)

        except Exception as e:
            self.get_logger().info(f'womp womp: {e}')
            self.busy = False
        
    
    def path_done_callback(self, msg: Bool):
        if msg.data:
            if self.go_home: 

                if self.curr_cluster_loc is None: 
                    self.busy = False
                    return
                if np.allclose(self.robot_point, self.curr_cluster_loc, atol=3):  
                    self.save_map("ros2_map")

                    self.send_request(0)

            self.get_logger().info("Ready for next frontier")
            self.busy = False
            self.curr_cluster_loc = None



def main(args=None):
    rclpy.init(args=args)

    node = Explorer()
    executor = MultiThreadedExecutor(num_threads=40)

    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        # pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()