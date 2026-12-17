import math
import time

import numpy as np
from scipy.ndimage import binary_dilation
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, TwistStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException

from astar import a_star, world_to_grid, grid_to_world, traversable_trajectory
from dwa import DWAConfig, dwa_control, braking_clear
from frontier import (distance_field, frontier_closed, frontier_clusters,
                      frontier_target_cells, initial_turn, path_from_predecessors,
                      select_frontier, standoff_path)

FRONTIER_BLACKLIST_RADIUS = 0.5  # [m] around frontier cells that could not be closed
FRONTIER_MAP_WAIT = 2.0  # [s] wait for a map publication before rejecting a reached frontier


def pose_xyyaw(transform):
    q = transform.transform.rotation
    return (transform.transform.translation.x, transform.transform.translation.y,
            math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))


class RobotNavigation(Node):
    def __init__(self):
        super().__init__('robot_navigation_node')
        self.dwa_cfg = DWAConfig()

        # auto-explore flag
        self.declare_parameter('explore', False)
        self.declare_parameter('map_topic', '/map')  # /map_nav = SLAM map + LIDAR free space
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('tf_timeout', 1.0)
        self.declare_parameter('odom_timeout', 0.5)
        self.base_frame = self.get_parameter('base_frame').value
        self.scan_timeout = self.get_parameter('scan_timeout').value
        self.tf_timeout = self.get_parameter('tf_timeout').value
        self.odom_timeout = self.get_parameter('odom_timeout').value
        for field in ('max_linear_vel', 'min_linear_vel', 'max_angular_vel', 'min_angular_vel',
                      'max_linear_acc', 'max_angular_acc', 'robo_radius',
                      'inflation_radius', 'lidar_max_range', 'safety_margin', 'reaction_time'):
            self.declare_parameter(field, getattr(self.dwa_cfg, field))
            setattr(self.dwa_cfg, field, self.get_parameter(field).value)
        self.is_exploring = self.get_parameter('explore').value
        self.declare_parameter('frontier_strategy', 'utility')
        self.declare_parameter('frontier_min_size', 10)       # [cells]
        self.declare_parameter('frontier_dist_bias', 1.0)     # [m]
        self.declare_parameter('frontier_standoff', 1.0)      # [m] stop before the frontier
        self.declare_parameter('frontier_min_drive', 1.0)     # [m] shortest drive towards a frontier
        self.frontier_strategy = self.get_parameter('frontier_strategy').value
        if self.frontier_strategy not in ('utility', 'nearest'):
            raise ValueError('frontier_strategy must be utility or nearest.')
        self.frontier_min_size = int(self.get_parameter('frontier_min_size').value)
        self.frontier_dist_bias = float(self.get_parameter('frontier_dist_bias').value)
        self.frontier_standoff = float(self.get_parameter('frontier_standoff').value)
        self.frontier_min_drive = float(self.get_parameter('frontier_min_drive').value)
        self.goal_cells = None           # world (x, y) of the frontier cells around the target
        self.goal_truncated = False      # path ends before the frontier (standoff)
        self.goal_frontier_cell = None   # world (x, y) of the nearest cell of the chosen cluster
        self.frontier_blacklist = []     # world (x, y) of frontiers reached but never closed
        self.last_stuck_target = None    # goal_frontier_cell of the previous stuck event
        self.exploration_start = None    # odometry (x, y) at the start of the active path
        self.frontier_arrival = None     # time we reached a frontier and began waiting for /map
        self.frontier_path_tail = []     # unused part of the path beyond the observation point
        # store init map as unknown
        self.init_map_data = None

        # stuck detection
        self.last_position = None
        self.last_motion_target = None
        self.last_heading_error = None
        self.last_position_time = self.get_clock().now()
        self.stuck_timeout = 3.0 
        self.stuck_distance = 0.05 # maximum distance 
        self.replan_cooldown = 5.0 # replan after this time
        self.last_replan_time = None
        self.current_goal = None
        self.last_plan_time = None
        self.last_stop_reason = None

        # tf2 - localisation in a space
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # subscribers
        self.map_sub = self.create_subscription(OccupancyGrid, self.get_parameter('map_topic').value, self.map_callback, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)) # map
        self.scan_sub = self.create_subscription(LaserScan,     '/scan',      self.scan_callback, qos_profile_sensor_data) # lidar
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_sensor_data)
        self.goal_sub = self.create_subscription(PoseStamped,   '/goal_pose', self.goal_callback, 10) # pointing a goal point from rviz2

        # publishers
        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel',      10) # velocities
        self.path_pub = self.create_publisher(Path,  '/planned_path', 10) # planned path

        # robot and map state
        self.grid_map = None
        self.raw_grid = None # obstacles + unknown, without inflation (DWA fallback)
        self.map_resolution = 0.05 # grid size [meters]
        self.map_origin = [0.0, 0.0, 0.0] # left-bottom corner
        self.latest_scan = None
        self.last_scan_time = None
        self.last_odom_time = None
        self.odom_pose = None
        self.measured_v, self.measured_w = 0.0, 0.0

        self.path = []
        self.target_idx = 0
        self.near_target_pos = 0.15 # avoid skipping too far ahead around corners

        self.current_v = 0.0
        self.current_w = 0.0
        self._recovery_dir = 1.0 # turn left (1.0) or right (-1.0) when stucks

        self.timer = self.create_timer(0.1, self.control_loop) # callback control loop every 0.1 s
        self.get_logger().info("Waiting for map...")

    def map_callback(self, msg):
        '''Transform SLAM into map'''
        self.map_resolution = msg.info.resolution
        q = msg.info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.map_origin = [msg.info.origin.position.x, msg.info.origin.position.y, yaw]
        data = np.array(msg.data).reshape((msg.info.height, msg.info.width))

        # -1 -> unknown, 0 -> free, >50 -> obstacle
        self.init_map_data = data 

        # binary mask (1 -> obstacle)
        raw = np.where(data > 50, 1, 0).astype(bool)
        radius = max(self.dwa_cfg.inflation_radius,
                     self.dwa_cfg.robo_radius + self.dwa_cfg.safety_margin)
        inflation_cells = max(1, math.ceil(radius/self.map_resolution + math.sqrt(2)/2))
        yy, xx = np.ogrid[-inflation_cells:inflation_cells+1, -inflation_cells:inflation_cells+1]
        inflated = binary_dilation(raw, structure=(xx*xx+yy*yy <= inflation_cells**2))
        # only observed free cells may be used by A* and DWA.
        self.grid_map = (inflated | (data != 0)).astype(np.uint8)
        self.raw_grid = (data != 0).astype(np.uint8)

        remaining = [(x, y, 0.0) for x, y in self.path[self.target_idx:]]
        if remaining and not traversable_trajectory(remaining, self.grid_map, self.map_resolution, self.map_origin):
            self.stop()
            self.path = []
            self.target_idx = 0
            self.publish_path_for_rviz()
            self.get_logger().warning('Mapa zmieniła przebieg trasy: STOP i ponowne planowanie.')

        if self.frontier_arrival is not None:
            self.frontier_arrival = None
            if not frontier_closed(data, self.cells_in_grid(self.goal_cells)):
                self.frontier_blacklist.append(self.goal_frontier_cell)
                self.get_logger().warning(
                    f'Eksploracja: granica przy celu pozostała po aktualizacji mapy, pomijam ją '
                    f'(zablokowane: {len(self.frontier_blacklist)}).')
            return

        # Keep a valid path until the robot has made useful progress in odometry.
        if (self.is_exploring and self.path and self.exploration_start is not None
                and self.odom_pose is not None
                and math.dist(self.exploration_start, self.odom_pose[:2]) >= self.frontier_min_drive
                and frontier_closed(data, self.cells_in_grid(self.goal_cells))):
            self.path = []
            self.target_idx = 0
            self.publish_path_for_rviz()
            self.get_logger().info('Eksploracja: granica odkryta po drodze, nowy cel.')

    def scan_callback(self, msg):
        '''Fcn for LiDAR subscriber'''
        self.latest_scan = msg
        self.last_scan_time = Time.from_msg(msg.header.stamp)

    def odom_callback(self, msg):
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        x, y = pose.position.x, pose.position.y
        if all(map(math.isfinite, (v, w, x, y, yaw))):
            self.measured_v, self.measured_w = v, w
            self.odom_pose = (x, y, yaw)
            self.last_odom_time = Time.from_msg(msg.header.stamp)

    def goal_callback(self, msg):
        '''Manual mode'''
        if self.grid_map is None or msg.header.frame_id not in ('', 'map'):
            self.get_logger().warning('Goal requires a map and frame_id=map.')
            return
        self.path = []
        self.stop()
        self.last_stop_reason = None # new goal -> report planning problems again
        self.is_exploring = False
        self.frontier_arrival = None
        self.get_logger().info("Manual goal received - auto-drive mode disable.")

        goal_x = msg.pose.position.x
        goal_y = msg.pose.position.y
        self.current_goal = (goal_x, goal_y)

        current_pose = self.get_robot_pose()
        if current_pose is not None:
            self.run_astar(current_pose[0], current_pose[1], goal_x, goal_y)

    def trigger_exploration(self):
        """Choose an eligible frontier and plan a path towards it."""
        pose = self.get_robot_pose()
        if pose is None or self.init_map_data is None:
            return

        self.stop()
        self.path = []
        self.target_idx = 0
        self.publish_path_for_rviz()
        self.current_goal = None
        self.goal_cells = None
        self.goal_frontier_cell = None
        self.goal_truncated = False
        self.exploration_start = None
        self.frontier_path_tail = []
        self.last_plan_time = self.get_clock().now()

        x, y, heading = pose
        start_grid = self.nearest_free_cell(*self.world_to_grid(x, y))
        if start_grid is None:
            self.halt('Eksploracja: brak wolnego pola startowego obok robota.')
            return

        prefer_nearest = self.frontier_strategy == 'nearest'
        turn_cost = None
        if prefer_nearest:
            dist, predecessors = distance_field(self.grid_map, start_grid, return_predecessors=True)
            metres_per_radian = self.dwa_cfg.max_linear_vel / max(self.dwa_cfg.max_angular_vel, 1e-6)

            def turn_cost(cell):
                path = path_from_predecessors(predecessors, start_grid, cell)
                return metres_per_radian * initial_turn(path, heading, self.map_resolution, self.map_origin[2])
        else:
            dist = distance_field(self.grid_map, start_grid)
        reachable = np.isfinite(dist)
        clusters = frontier_clusters(self.init_map_data, reachable, self.frontier_min_size)
        choice = None
        if clusters:
            blacklist = [tuple(c) for c in self.cells_in_grid(self.frontier_blacklist)]
            choice = select_frontier(clusters, dist, self.map_resolution, self.frontier_dist_bias,
                                     blacklist, FRONTIER_BLACKLIST_RADIUS,
                                     min_dist=self.frontier_standoff + self.frontier_min_drive,
                                     prefer_nearest=prefer_nearest, turn_cost=turn_cost)
        if choice is None:
            self.halt(
                f'Eksploracja: brak osiągalnej granicy mapy '
                f'(pola dostępne: {np.count_nonzero(reachable)}, '
                f'fragmenty granicy: {len(clusters)}, '
                f'zablokowane: {len(self.frontier_blacklist)}). Czekam na nową mapę.')
            return

        idx, target_grid = choice
        if prefer_nearest:
            path = path_from_predecessors(predecessors, start_grid, target_grid)
        else:
            path = a_star(self.grid_map, start_grid, target_grid)
        if not path:
            self.halt('Eksploracja: nie udało się wyznaczyć trasy do wybranej granicy.')
            return

        world_path = [self.grid_to_world(p[0], p[1]) for p in path]
        self.path, self.goal_truncated = standoff_path(world_path, self.frontier_standoff,
                                                       self.frontier_min_drive)
        if prefer_nearest and self.goal_truncated:
            self.frontier_path_tail = world_path[len(self.path):]
        self.current_goal = self.path[-1]
        target_cells = frontier_target_cells(clusters[idx], target_grid,
                                             self.frontier_standoff / self.map_resolution)
        self.goal_cells = [self.grid_to_world(r, c) for r, c in target_cells]
        self.last_position = None  # restart stuck timer: planning and turning are not being stuck
        self.exploration_start = self.odom_pose[:2] if self.odom_pose is not None else None
        self.goal_frontier_cell = self.grid_to_world(*target_grid)
        self.target_idx = 0
        self.last_stop_reason = None
        self.publish_path_for_rviz()
        frontier_distance = dist[target_grid] * self.map_resolution
        drive_distance = sum(math.dist(a, b) for a, b in zip(self.path, self.path[1:]))
        self.get_logger().info(
            f'Eksploracja: strategia {self.frontier_strategy}, granica {len(clusters[idx])} komórek, '
            f'do granicy {frontier_distance:.2f} m, do punktu zatrzymania {drive_distance:.2f} m, '
            f'cel ({self.current_goal[0]:.2f}, {self.current_goal[1]:.2f})')


    def run_astar(self, start_x, start_y, goal_x, goal_y):
        '''Operate A* algorithm'''
        # stop before planning
        self.stop()
        self.path = []
        self.target_idx = 0
        self.last_plan_time = self.get_clock().now()
        # convert meteres to matrix indicies
        raw_start = self.world_to_grid(start_x, start_y)
        raw_goal  = self.world_to_grid(goal_x,  goal_y)

        # if too close to obstacles, find the nearest free point
        start_grid = self.nearest_free_cell(*raw_start)
        goal_grid  = self.nearest_free_cell(*raw_goal)

        if start_grid is None:
            self.halt('A*: brak wolnego pola startowego obok robota.')
            return False
        if goal_grid is None:
            self.halt('A*: brak wolnego pola w pobliżu celu.')
            return False
        grid_path = a_star(self.grid_map, start_grid, goal_grid)

        if not grid_path:
            # halt() logs once per reason, so retries every second do not flood the log
            self.halt('A*: nie znaleziono trasy do celu.')
            return False

         # convert matrix indicies to meters
        self.path       = [self.grid_to_world(p[0], p[1]) for p in grid_path]
        self.target_idx = 0
        self.publish_path_for_rviz()
        self.last_position = None  # restart stuck timer for the new path
        return True

    def nearest_free_cell(self, grid_row, grid_col, search_radius=8):
        '''Find nearest free cell'''
        rows, cols = self.grid_map.shape
        # if free, return the current index
        if (0 <= grid_row < rows and 0 <= grid_col < cols and self.grid_map[grid_row, grid_col] == 0):
            return (grid_row, grid_col)

        # check neighborhood to find free cell
        for r in range(1, search_radius + 1):
            for dr in range(-r, r + 1):
                for dc in range(-r, r + 1):
                    if abs(dr) != r and abs(dc) != r: continue
                    nr, nc = grid_row + dr, grid_col + dc
                    if 0 <= nr < rows and 0 <= nc < cols:
                        if self.grid_map[nr, nc] == 0:
                            return (nr, nc)
        return None


    def check_if_stuck(self, pose, target):
        '''Replan after a lack of translation or progress towards the target heading.'''
        now = self.get_clock().now()
        x, y, heading = pose
        target_heading = math.atan2(target[1] - y, target[0] - x)
        heading_error = abs(math.remainder(target_heading - heading, math.tau))
        if self.last_position is None or self.last_motion_target != target:
            self.last_motion_target = target
            self.last_heading_error = heading_error

        if (self.last_position is None or
                math.dist(self.odom_pose[:2], self.last_position[:2]) > self.stuck_distance or
                self.turn_made_progress(heading_error)):
            self.last_position = self.odom_pose
            self.last_heading_error = heading_error
            self.last_position_time = now
            return False

        # time stuck detection
        elapsed = (now - self.last_position_time).nanoseconds / 1e9
        if elapsed < self.stuck_timeout:
            return False

        # time from last replan
        if self.last_replan_time is not None:
            if (now - self.last_replan_time).nanoseconds / 1e9 < self.replan_cooldown:
                return False

        self.get_logger().warn("Stuck - attempting to escape...")
        self.last_replan_time = now
        self.last_position = self.odom_pose
        self.last_heading_error = heading_error
        self.last_position_time = now

        # stuck during exploration -> change goal point; stuck twice on the same frontier -> skip it
        if self.is_exploring:
            target = self.goal_frontier_cell
            if (target is not None and self.last_stuck_target is not None
                    and math.hypot(target[0] - self.last_stuck_target[0],
                                   target[1] - self.last_stuck_target[1]) < FRONTIER_BLACKLIST_RADIUS):
                self.frontier_blacklist.append(target)
                self.last_stuck_target = None
                self.get_logger().warning(
                    f'Eksploracja: dwa razy zablokowany przy tej samej granicy, pomijam ją '
                    f'(zablokowane: {len(self.frontier_blacklist)}).')
            else:
                self.last_stuck_target = target
            self.trigger_exploration()
        elif self.current_goal is not None:
            if not self.run_astar(x, y, *self.current_goal):
                self.path = []
        return True

    def turn_made_progress(self, heading_error):
        turned = abs(math.remainder(self.odom_pose[2] - self.last_position[2], math.tau))
        min_turn = min(0.10, 0.5 * self.dwa_cfg.max_angular_vel * self.stuck_timeout)
        return 0.0 < min_turn <= turned and self.last_heading_error - heading_error >= min_turn

    def continue_to_frontier(self, pose):
        if (not self.frontier_path_tail or
                frontier_closed(self.init_map_data, self.cells_in_grid(self.goal_cells))):
            return False
        remaining = [pose] + [(x, y, 0.0) for x, y in self.frontier_path_tail]
        if not traversable_trajectory(remaining, self.grid_map, self.map_resolution, self.map_origin):
            return False
        self.path = self.frontier_path_tail
        self.frontier_path_tail = []
        self.current_goal = self.path[-1]
        self.target_idx = 0
        self.goal_truncated = False
        self.publish_path_for_rviz()
        return True

    def control_loop(self):
        '''Main control function'''
        if (self.latest_scan is None or self.last_scan_time is None
                or not 0 <= (self.get_clock().now()-self.last_scan_time).nanoseconds/1e9 <= self.scan_timeout):
            self.stop()
            return
        now = self.get_clock().now()
        scan_age = (now-self.last_scan_time).nanoseconds/1e9
        if (self.last_odom_time is None
                or not 0 <= (now-self.last_odom_time).nanoseconds/1e9 <= self.odom_timeout
                or not self.latest_scan.ranges
                or not any((math.isfinite(r) and r >= self.latest_scan.range_min)
                           or r == math.inf for r in self.latest_scan.ranges)):
            self.stop()
            return
        try:
            nearby = self.scan_in_base(self.latest_scan)
        except (LookupException, ConnectivityException, ExtrapolationException):
            self.stop()
            return
        # independent of the SLAM map
        if not braking_clear(self.measured_v, self.measured_w, nearby, self.dwa_cfg, scan_age):
            self.halt('Przeszkoda na drodze hamowania: STOP na podstawie LIDAR-u.')
            return
        if not self.path:
            self.stop()
            if self.frontier_arrival is not None:
                if (now - self.frontier_arrival).nanoseconds / 1e9 < FRONTIER_MAP_WAIT:
                    return
                self.frontier_arrival = None
            if (self.grid_map is not None and (self.last_plan_time is None
                    or (now-self.last_plan_time).nanoseconds/1e9 >= 1.0)):
                if self.is_exploring:
                    self.trigger_exploration()
                elif self.current_goal is not None:
                    pose = self.get_robot_pose()
                    if pose is not None:
                        self.run_astar(pose[0], pose[1], *self.current_goal)
            return

        current_pose = self.get_robot_pose()
        if current_pose is None:
            self.stop()
            return
        x, y, theta = current_pose

        target_x, target_y = self.path[self.target_idx]
        # goal reached
        if math.hypot(target_x - x, target_y - y) < self.near_target_pos:
            self.target_idx += 1 # next point    

            if self.target_idx >= len(self.path):
                if self.is_exploring and self.continue_to_frontier(current_pose):
                    return
                self.path = []
                self.current_goal = None
                self.publish_velocity(Twist())
                self.current_v, self.current_w = 0.0, 0.0

                # explore mode -> find new goal point
                if self.is_exploring:
                    if (not self.goal_truncated and self.goal_frontier_cell is not None
                            and not frontier_closed(self.init_map_data, self.cells_in_grid(self.goal_cells))):
                        self.frontier_arrival = now
                else:
                    self.get_logger().info("Manual goal reached.")
                return

            target_x, target_y = self.path[self.target_idx]

        if self.check_if_stuck(current_pose, (target_x, target_y)):
            return

        # avoid obstacles
        try:
            obstacles = self.scan_to_coords(x, y, theta, self.latest_scan)
        except (LookupException, ConnectivityException, ExtrapolationException):
            self.stop()
            return
        best_v, best_w = dwa_control(
            current_pose, (self.measured_v, self.measured_w),
            (target_x, target_y), obstacles,
            self.grid_map, self.map_resolution, self.map_origin, self.dwa_cfg,
            fallback_grid=self.raw_grid)
        if not braking_clear(best_v, best_w, nearby, self.dwa_cfg, scan_age):
            self.halt('Planowany ruch nie zapewnia miejsca na hamowanie: STOP.')
            return

        msg = Twist()
        msg.linear.x, msg.angular.z = best_v, best_w
        self.publish_velocity(msg)
        self.last_stop_reason = None

        self.current_v, self.current_w = best_v, best_w

    def scan_to_coords(self, rx, ry, th, scan):
        # A lidar offset must come from TF, not an assumption that it is at the base origin.
        t = self.tf_buffer.lookup_transform('map', scan.header.frame_id, Time.from_msg(scan.header.stamp))
        q = t.transform.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        sx, sy = t.transform.translation.x, t.transform.translation.y
        return [(sx+r*math.cos(yaw+scan.angle_min+i*scan.angle_increment),
                 sy+r*math.sin(yaw+scan.angle_min+i*scan.angle_increment))
                for i, r in enumerate(scan.ranges)
                if math.isfinite(r) and scan.range_min <= r < min(scan.range_max, self.dwa_cfg.lidar_max_range)]

    def scan_in_base(self, scan):
        # compensate movement since the scan using odom, without map -> odom.
        laser = self.tf_buffer.lookup_transform('odom', scan.header.frame_id, Time.from_msg(scan.header.stamp))
        base = self.tf_buffer.lookup_transform('odom', self.base_frame, Time())
        lx, ly, la = pose_xyyaw(laser)
        bx, by, ba = pose_xyyaw(base)
        dx, dy = lx-bx, ly-by
        sx, sy = math.cos(ba)*dx + math.sin(ba)*dy, -math.sin(ba)*dx + math.cos(ba)*dy
        return [(sx+r*math.cos(la-ba+scan.angle_min+i*scan.angle_increment),
                 sy+r*math.sin(la-ba+scan.angle_min+i*scan.angle_increment))
                for i, r in enumerate(scan.ranges)
                if math.isfinite(r) and scan.range_min <= r < min(scan.range_max, self.dwa_cfg.lidar_max_range)]

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', self.base_frame, Time())
            age = (self.get_clock().now()-Time.from_msg(t.header.stamp)).nanoseconds/1e9
            if not 0 <= age <= self.tf_timeout:
                return None
            q = t.transform.rotation
            return (t.transform.translation.x, t.transform.translation.y,
                    math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None

    def world_to_grid(self, x, y):
        return world_to_grid(x, y, self.map_resolution, self.map_origin)

    def cells_in_grid(self, points):
        '''World (x, y) points -> (N, 2) grid indices in the current map (the SLAM origin can move).'''
        return np.array([self.world_to_grid(x, y) for x, y in points], dtype=int).reshape(-1, 2)

    def grid_to_world(self, r, c):
        return grid_to_world(r, c, self.map_resolution, self.map_origin)
    
    def publish_path_for_rviz(self):
        '''Visualize planned path'''
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for p in self.path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.orientation.w = 1.0
            pose.pose.position.x = p[0]
            pose.pose.position.y = p[1]
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def publish_velocity(self, velocity):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist = velocity
        self.cmd_vel_pub.publish(msg)

    def stop(self):
        self.publish_velocity(Twist())
        self.current_v, self.current_w = 0.0, 0.0

    def halt(self, reason):
        if reason != self.last_stop_reason:
            self.get_logger().warning(reason)
            self.last_stop_reason = reason
        self.stop()


def main(args=None):
    # Without rclpy's own SIGINT handler the context stays valid after Ctrl+C,
    # so the final STOP command can still be published.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = RobotNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Stopping...")
    finally:
        if rclpy.ok():
            for _ in range(3):
                node.stop()
                time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
