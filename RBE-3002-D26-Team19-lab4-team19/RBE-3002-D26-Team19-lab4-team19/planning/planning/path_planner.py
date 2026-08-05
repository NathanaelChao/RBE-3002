#!/usr/bin/env python3
from __future__ import annotations
from typing import List, Tuple
import numpy.typing as npt

from rclpy.node import Node

import numpy as np
import math
import rclpy
from geometry_msgs.msg import Point, PoseStamped, PointStamped
from  nav_msgs.msg import OccupancyGrid, Path, MapMetaData, GridCells
from nav_msgs.srv import GetPlan
import cv2 as cv

from priority_queue import PriorityQueue 

import tf2_geometry_msgs

from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy, ReliabilityPolicy
from tf2_ros.transform_listener import TransformListener
from tf2_ros.buffer import Buffer
from scipy.spatial.transform import Rotation 
from scipy import ndimage

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

import numpy as np
from std_msgs.msg import Bool


class GraphNode():
    def __init__(self,pose,parent,cost):
        self.pose = pose
        self.parent = parent
        self.cost = cost
    
    def __eq__(self,other):
        return self.pose[0] == other.pose[0] and \
               self.pose[1] == other.pose[1]
    
    def __lt__(self,other):

        return id(self) < id(other)


class PathPlanner(Node):
    def __init__(self):
        # INDIVIDUAL 

        # TODO: Initialize the node and call it "path_planner"
        super().__init__('path_planner')
        # TODO: Create Quality of Service (QoS) policy. Include a profile, depth, and durablilty policy. 
        # Hint: See the ROS 2 Docs if you get stuck!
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

        self.tlocqos2 = QoSProfile(
            history = HistoryPolicy.KEEP_LAST, 
            depth = 20,
            durability = DurabilityPolicy.TRANSIENT_LOCAL,
            reliability = ReliabilityPolicy.RELIABLE
        )
        self.cb_group = ReentrantCallbackGroup()
        # TODO: Subscribe to the map topic
        self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.handle_map, tlocqos, callback_group=self.cb_group)
        # TODO: Subscribe to the clicked_point topic
        self.sub_clicked_point = self.create_subscription(PointStamped, '/clicked_point', self.clicked_point, nodurqos, callback_group=self.cb_group)
        # TODO: Create a new publisher for '/map/safe' that publishes a message of type OccupancyGrid
        self.pub_map_safe = self.create_publisher(OccupancyGrid, '/map/safe', tlocqos)
        # TODO: Create other publishers with varying message types (GridCells, etc) for visualizing data in Rviz
        self.visited_publisher = self.create_publisher(GridCells, '/path_planner/visited', tlocqos)
        self.obs_publisher = self.create_publisher(GridCells, '/path_planner/obs', tlocqos)
        self.safe_publisher = self.create_publisher(GridCells, '/path_planner/safe', tlocqos)
        self.click_publisher = self.create_publisher(GridCells, '/path_planner/click', tlocqos)
        self.path_publisher = self.create_publisher(GridCells, '/path_planner/path', tlocqos)
        self.map_publisher = self.create_publisher(Path, '/nav_path', 10)
        self.robot_point_sub = self.create_subscription(Point, '/robot_point', self.update_point, 10, callback_group = self.cb_group)
        # self.path_done_sub = self.create_subscription(Bool, '/path_done', self.path_done_callback, 10, callback_group= self.cb_group)
        
        self.pub_busy = self.create_publisher(Bool, '/busy_update', tlocqos)


        # TODO: Create service to process GetPlan service requests. See https://docs.ros.org/en/humble/p/nav_msgs/srv/GetPlan.html
        self.serv_get_plan = self.create_service(GetPlan, 'request_plan', self.plan_path, callback_group=self.cb_group)

        # numpy array of cell values
        self.map = None
        self.map_data = MapMetaData()

        # TODO: Setup TF Buffer and listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.padding = 4

        self.graph = {}
        self.point = Point()
        self.point.x = 0.
        self.point.y = 0.
        self.point.z = 0.
        self.start_pose = True

        self.list_path = []
        

    def clicked_point(self, msg: PointStamped):
        """
        Prints the value of a clicked point
        :param msg      Point   The point to get data on
        """
        location = self.world_to_grid(self.map_data, msg.point)
        value = self.get_cell_value(location)
        self.get_logger().info(f'{value}, {location}')

        cells = GridCells()
        cells.cell_width = self.map_data.resolution
        cells.cell_height = self.map_data.resolution
        cells.header.stamp = self.get_clock().now().to_msg()
        cells.header.frame_id = 'map'
        for index in [location]:
            p = self.grid_to_world(self.map_data,index[:2])  
            # print(p)          
            cells.cells.append(p)
        # print(cells)
        self.click_publisher.publish(cells)

    def update_point(self, msg: Point):
        
        """
        Gets current point and saves input point as robot_point
        """
        self.point = msg
        self.start_pose = msg
        if self.start_pose:
            self.start_pose = False


    @staticmethod
    def obstacle_expansion(original_map:npt.NDArray[np.int32], padding:int):
        """
        Expands obstacles to be "padding" larger in all directions
        :param original_map     ndarray     Map of obstacles
        :param padding          int         Number of cells from obstacle to consider unsafe
        :return                 ndarray     Map of safe configuration space.
        """
        # INDIVIDUAL
        d_size = padding * 2 + 1
        g_size = 15

        # mask = original_map == 100
        new_map = cv.dilate(original_map, np.ones((d_size,d_size), dtype=np.uint8))
        mask1 = new_map == 100
        # new_map[mask] = 200

        mask = new_map == -1
        new_map = cv.GaussianBlur(new_map, (g_size,g_size), 0)
        new_map[mask] = -1
        new_map[mask1] = 100
        return new_map
        


    def handle_map(self, map:OccupancyGrid):
        """
        Recieve raw map, convert to numpy array, expand obstacles.
        Save safe map and republish. 
        :param map      OccupancyGrid   The current map.
        """
        # INDIVIDUAL

        # TODO Convert map to 2D numpy array (See np.asarray)
        map_array = np.asarray(map.data, dtype=np.int16).reshape(map.info.height, map.info.width)

        # TODO Expand obstacles so your map represents where the robots center could be. 
        expanded_obstacles = self.obstacle_expansion(map_array, self.padding)

        one_dimensional = []
        for row in expanded_obstacles:
            for col in row:
                val = int(col)
                if val > 100:
                    val = -1
                one_dimensional.append(val)
        
        # print(one_dimensional)
        # TODO Store safe numpy array map to self.map and MapMetaData as member variables
        
        self.map = np.array(one_dimensional, dtype=np.int16)
        self.map_data = map.info

        # TODO Create OccupancyGrid from safe numpy array map
        new_grid = OccupancyGrid()
        new_grid.header.stamp = self.get_clock().now().to_msg()
        new_grid.header.frame_id = 'map'
        new_grid.info = self.map_data
        new_grid.data = self.map.tolist()

        # print(one_dimensional)
        # obs = self.get_obs()
        # self.draw_obs(obs)
        # safe = self.get_safe()
        # self.draw_safe(safe)

        msg = Bool()

        if len(self.list_path) > 0: 
            for p in self.list_path: 
                if self.get_cell_value(p) > 90: 
                    self.get_logger().info(f'path in obstable changing !!!!')

                    msg.data = True
        else: 
            msg.data = False

        self.pub_busy.publish(msg)


        # TODO Publish safe OccupancyGrid
        self.pub_map_safe.publish(new_grid)





    

    def get_obs(self): 
        row_len = self.map_data.width
        obs_coords = []
        for i, point in enumerate(self.map): 
            if point > 50: 
                x = i % row_len
                y = int((i - x) / row_len)
                obs_coords.append((x, y))
        # print(obs_coords)
        return obs_coords

    def draw_obs(self, obs):
        cells = GridCells()
        cells.cell_width = self.map_data.resolution
        cells.cell_height = self.map_data.resolution
        cells.header.stamp = self.get_clock().now().to_msg()
        cells.header.frame_id = 'map'
        for index in obs:
            p = self.grid_to_world(self.map_data,index[:2])  
            # print(p)          
            cells.cells.append(p)
        # print(cells)
        self.obs_publisher.publish(cells)

    def get_safe(self): 
        row_len = self.map_data.width
        obs_coords = []
        for i, point in enumerate(self.map): 
            if point < 50: 
                x = i % row_len
                y = int((i - x) / row_len)
                obs_coords.append((x, y))
        # print(obs_coords)
        return obs_coords

    def draw_safe(self, safe):
        cells = GridCells()
        cells.cell_width = self.map_data.resolution
        cells.cell_height = self.map_data.resolution
        cells.header.stamp = self.get_clock().now().to_msg()
        cells.header.frame_id = 'map'
        for index in safe:
            p = self.grid_to_world(self.map_data,index[:2])  
            # print(p)          
            cells.cells.append(p)
        # print(cells)
        self.safe_publisher.publish(cells)


    @staticmethod
    def grid_to_world(mapdata: MapMetaData, p: tuple[int, int]) -> Point:
        """
        Transforms a cell coordinate in the occupancy grid into a world coordinate.
        :param mapdata [MapMetaData] The map information.
        :param p [(int, int)] The cell coordinate.
        :return        [Point]         The position in the world.
        """
        # INDIVIDUAL
        res = mapdata.resolution
        origin = mapdata.origin.position
        quat = mapdata.origin.orientation
        (roll , pitch , yaw) = Rotation.from_quat([ quat.x, quat.y, quat.z, quat.w]).as_euler('xyz')
        angle = yaw

        x_map = (p[0] * res)
        y_map = (p[1] * res)

        x_rotated = x_map * math.cos(angle) - y_map * math.sin(angle)
        y_rotated = x_map * math.sin(angle) + y_map * math.cos(angle)

        x_world = x_rotated + origin.x
        y_world = y_rotated + origin.y

        # x_world =  origin.x
        # y_world =  origin.y


        world_point = Point()
        world_point.x = x_world
        world_point.y = y_world
        world_point.z = 0.0

        return world_point


        
    @staticmethod
    def world_to_grid(mapdata: MapMetaData, wp: Point) -> tuple[int, int]:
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

        x_origin_diff = (wp.x - origin.x)
        y_origin_diff = (wp.y - origin.y)

        x_map = (x_origin_diff * math.cos(angle) + y_origin_diff * math.sin(angle))/res
        y_map = (y_origin_diff * math.cos(angle) - x_origin_diff * math.sin(angle))/res
        
        x_map = round(x_map)
        y_map = round(y_map)

        return [x_map, y_map]


    @staticmethod
    def euclidean_distance(p1: tuple[float, float], p2: tuple[float, float]) -> float:
        """
        Calculates the Euclidean distance between two points.
        :param p1 [(float, float)] first point.
        :param p2 [(float, float)] second point.
        :return   [float]          distance.
        """
        # INDIVIDUAL
        d_x = p2[0] - p1[0]
        d_y = p2[1] - p1[1]
        distance = math.sqrt(math.pow(d_x, 2) + math.pow(d_y, 2))
        return distance

    def build_path_message(self, path: list[tuple[int, int]]) -> Path:
        """
        Converts a list of cell coordinates to a Path Message
        :param path     [(int,int)]     The cell coordinates corresponding to the current map
        :return         Path            
        """
        # INDIVIDUAL
        world_points = []
        for point in path:
            pathPose = PoseStamped()
            pathPose.header.stamp = self.get_clock().now().to_msg()
            pathPose.header.frame_id = 'map'

            pathPose.pose.position = self.grid_to_world(self.map_data, point)
            # transformed_pose = self.tf_buffer.transform(pathPose, "odom")
            transformed_pose = pathPose
            world_points.append(transformed_pose)
        

        new_path = Path()
        new_path.header.stamp = self.get_clock().now().to_msg()
        new_path.header.frame_id = 'odom' # Would odom represent real world?
        new_path.poses = world_points

        return new_path

    def get_cell_value(self, p: tuple[int, int]) -> int:
        # takes in grid coordinates
        if self.map is None:
            return -1
        if p is None: 
            return 200
        x, y = p
        width = self.map_data.width
        height = self.map_data.height
        # if x+ y*width < - len(self.map): 
        #     x+=2
        # if x+ y*width > len(self.map): 
        #     x-=2
        if x+ y*width < 0 or x+ y*width > len(self.map): 
            return -1
        return self.map[x+ y*width]
    
    
    def set_cell_value(self, p: tuple[int, int], value: int) -> int:
        # takes in grid coordinates
        if self.map is None:
            return -1
        x, y = p
        width = self.map_data.width
        height = self.map_data.height
        self.map[x+ y*width] = value



    def neighbors_of_4(self,p: tuple[int, int]) -> list[tuple[int, int]]:
        """
        Returns the safe 4-neighbors cells of (x,y) in the occupancy grid.
        :param p       [(int, int)]    The coordinate in the grid.
        :return        [[(int,int)]]   A list of walkable in 4 cardinal directions.
        """
        # INDIVIDUAL
        width = self.map_data.width
        height = self.map_data.height
        x, y = p
        left = (x-1, y)
        right = (x+1, y)
        top = (x, y+1)
        bottom = (x, y-1)
        neighbors = [left, right, top, bottom]
        safe = []
        for neighbor in neighbors:
            if self.get_cell_value(neighbor) < 50:
                safe.append(neighbor)
        return safe

    
    def neighbors_of_8(self, p: tuple[int, int]) -> list[tuple[int, int]]:
        """
        Returns the safe 8-neighbors cells of (x,y) in the occupancy grid.
        :param p       [(int, int)]    The coordinate in the grid.
        :return        [[(int,int)]]   A list of walkable in 4 cardinal directions.
        """
        # INDIVIDUAL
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
        safe = []
        for neighbor in neighbors:
            if neighbor[0] < self.map_data.width and neighbor[1]<self.map_data.height:
                if self.get_cell_value(neighbor) >= 0 and self.get_cell_value(neighbor) < 50: 
                    safe.append(neighbor)
        return safe
    
    def neighbor_dir(self, p): 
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
        for n in neighbors: 
            temp_n = [n[0], n[1]]
            if n[0] < self.map_data.width: 
                temp_n[0] += 1
            if n[0] > self.map_data.width: 
                temp_n[0] -= 1
            if n[1] < self.map_data.height: 
                temp_n[1] += 1
            if n[1] < self.map_data.height: 
                temp_n[1] -= 1
            n = tuple(temp_n)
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
        return ndirs


    def get_edge_cost(self,p1: tuple[int, int],p2: tuple[int, int]):
        """
        Compute cost to traverse between 2 nodes.
        :param p1       [(int, int)]    The coordinate in the grid of start.
        :param p2       [(int, int)]    The coordinate in the grid of end.

        """
        # INDIVIDUAL
        p1_cost = self.get_cell_value(p1) if self.get_cell_value(p1) >= 0 else 100
        p2_cost = self.get_cell_value(p2) if self.get_cell_value(p2) >= 0 else 100
        cost = self.euclidean_distance(p1, p2) + (p1_cost + p2_cost)**2
        return cost

    def draw_visited(self,visited):
        """
        Draw set of visited node as GridCells message.
        """
        cells = GridCells()
        cells.cell_width = self.map_data.resolution
        cells.cell_height = self.map_data.resolution
        cells.header.stamp = self.get_clock().now().to_msg()
        cells.header.frame_id = 'map'
        for index in visited:
            p = self.grid_to_world(self.map_data,index[:2])  
            # print(p)          
            cells.cells.append(p)
        self.visited_publisher.publish(cells)

    def draw_path(self,visited):
        """
        Draw set of path nodes as GridCells message.
        """
        cells = GridCells()
        cells.cell_width = self.map_data.resolution
        cells.cell_height = self.map_data.resolution
        cells.header.stamp = self.get_clock().now().to_msg()
        cells.header.frame_id = 'map'
        for index in visited:
            p = self.grid_to_world(self.map_data,index[:2])  
            # print(p)          
            cells.cells.append(p)
        self.path_publisher.publish(cells)

    def build_path(self,final_node: GraphNode):
        """
        Given goal node from search tree, build path from start to goal to get there
        """

        current_node = final_node
        path = []
        while current_node is not None:
            path.append(current_node.pose)
            current_node= current_node.parent
        return path[::-1]


    def a_star(self, start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]]:
        """
        Runs A* search from start coordinate to end coordinate using class member map.
        :param start    [[(int,int)]]     start coordinate in map    
        :param goal     [[(int,int)]]      goal coordinate in map    
        :return

        """
        # Temporarily remove map subscriber to avoid breaks
        # self.destroy_subscription(self.sub_map)
        # self.sub_map = None

        # Puts values into a PriorityQueue to explore
        frontier = PriorityQueue()
        frontier.put(start, 0)
        came_from = {}
        cost_so_far = {}
        came_from[start] = None
        cost_so_far[start] = 0
        self.graph = {}
        visited = {}
        visited[start] = start
        while not frontier.empty():
            current = frontier.get()
            
            test = []
            for v in visited: 
                test.append(v)
            #
            # self.draw_visited(test)

            if current == goal:
                break

            for next in self.neighbors_of_8(current):
                new_cost = cost_so_far[current] + self.get_edge_cost(current, next)
                if next not in cost_so_far or new_cost < cost_so_far[next]:
                    cost_so_far[next] = new_cost
                    priority = new_cost + self.get_edge_cost(goal, next)
                    frontier.put(next, priority)
                    came_from[next] = current
                    visited[next] = next

        # Create and print the explored and actual
        # self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.handle_map, self.tlocqos2, callback_group=self.cb_group)

        for node in came_from:
            new_node = GraphNode(node, came_from[node], cost_so_far[node])
            self.graph[node] = new_node

        if goal not in came_from:
            waveform = list(visited.keys())
            #self.draw_visited(waveform)
            return []
        
        current = goal
        path = [current]
        # print(goal)
        # print(came_from)
        # print(came_from[(17, 17)])
        # print(came_from[goal])
        #next = came_from[goal]
        # print(next)
        # print(cost_so_far[goal])
        #path = [goal, next]
        while current != start:
            current = came_from[current]
            if current is None:
                return []
            path.append(current)
            #next = came_from[next]
            #path.append(next)
        
        waveform = list(visited.keys())
        #waveform = []
        #for value in visited:
            #waveform.append(value)

        # print(visited)
        path.reverse()
        # print(visited)
        self.draw_path(path)
        #self.draw_visited(waveform)

        return path

    def plan_path(self, request: GetPlan.Request, response: GetPlan.Response): 
        """
        Plans a path between the current pose and the goal message locations.
        Internally uses A* to plan the optimal path.
        :param request  nav_msgs.srv._get_plan.GetPlan_Request  Start and End Pose for plan
        :param response nav_msgs.srv._get_plan.GetPlan_Response     Path
        :return         nav_msgs.srv._get_plan.GetPlan_Response     Path
        """
        # GROUP
        # TODO: Add error handling for if there is no map available
        if self.map is None:
            raise ValueError("No map.")
        # TODO: Find cell index of start and goal poses in map

        
        #start.point = request.start.pose.position
        start = self.point
        goal = request.goal.pose.position
        # print(self.grid_to_world(self.map_data, (29, 34)))
        msg = PointStamped()
        #msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.stamp = self.map_data.map_load_time
        msg.header.frame_id = "odom"
        msg.point.x = start.x
        msg.point.y = start.y
        msg.point.z = 0.0
        msg = (self.tf_buffer.transform(msg, 'map'))
        
        start.x = msg.point.x
        start.y = msg.point.y
        

        #start = self.tf_buffer.transform(request.start, 'odom')
        #start = start.pose.position

        start_map = self.world_to_grid(self.map_data, start)
        if(goal.z != 1.0):
            goal_map = self.world_to_grid(self.map_data, goal)
        else:
            goal_map = (int(goal.x), int(goal.y))


        

        while self.get_cell_value(goal_map) < 0: 
            # self.get_logger().info(f'goal in obstacle. fetching neighbors instead')
            neighbors = self.neighbors_of_8(goal_map)
            for n in neighbors: 
                if self.get_cell_value(n) >= 0: 
                    goal_map = n
    
        


        # TODO: Calculate a path using A* 

        list_path = self.a_star(tuple(start_map), tuple(goal_map))

        if len(list_path)== 0:
            response.plan =Path()


            return response
        
        # print(list_path)


        skip = 10
        if len(list_path) > skip: 
            waypoints = []
            for i, pnt in enumerate(list_path[2:]): 
                    # if (i%skip == 0 or pnt == list_path[-1]) and self.get_cell_value(pnt) < 85: 
                    if (i%skip == 0 or pnt == list_path[-1]): 
                        waypoints.append(pnt)
            list_path = waypoints

        self.list_path = list_path



        path_message = self.build_path_message(list_path)
        path_message.header.frame_id = 'robot_path'
        path_message.header.stamp = self.map_data.map_load_time

        response.plan = path_message

        return response

    @staticmethod
    def optimize_path(path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """
        Optimizes the path, removing unnecessary intermediate nodes.
        :param path [[(x,y)]] The path as a list of tuples (grid coordinates)
        :return     [[(x,y)]] The optimized path as a list of tuples (grid coordinates)
        """   
        # EXTRA CREDIT
        pass


    def neighbors_with_orientation(self,p: tuple[int, int,int]) -> list[tuple[int, int, int]]:
        """
        Returns the safe neighbours for nonholonomic robot with pose x,y,theta.
        :param mapdata [OccupancyGrid] The map information.
        :param p       [(int, int, int)]    The coordinate in the grid.
        :return        [[(int,int, int)]]   A list of walkable 8-neighbors.
        """
        # EXTRA CREDIT      
        pass



def main(args=None):
    rclpy.init(args=args)
    # TODO: add your node
    planner = PathPlanner()
    executor = MultiThreadedExecutor(num_threads=40)
    executor.add_node(planner)
    try:
        executor.spin()
    except KeyboardInterrupt: # when 'ctrl + C' is pressed
        executor.shutdown()
        planner.destroy_node()

if __name__ == '__main__':
    main()
