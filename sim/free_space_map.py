'''/map + /scan -> /map_nav: SLAM map extended with free space seen by the LIDAR.

slam_toolbox (Karto) sizes its map from obstacle hits only. With a short LIDAR (e.g. 2 m) in an
open room most rays return nothing, so the map stays a small rectangle around the obstacles seen
so far and the robot cannot plan beyond it. This node traces every ray into a large canvas
(free up to the obstacle, or up to free_range for rays that hit nothing) and publishes the SLAM
map grown with those free cells. SLAM obstacles and SLAM-known cells always win.
'''
import math

import numpy as np


class FreeCanvas:
    '''Fixed square grid centred on the map-frame origin that remembers cells seen free.'''

    def __init__(self, size_m=40.0, resolution=0.05):
        self.resolution = resolution
        self.cells = int(round(size_m / resolution))
        self.origin = (-size_m / 2.0, -size_m / 2.0)
        self.free = np.zeros((self.cells, self.cells), dtype=bool)

    def index(self, x, y):
        return (int(math.floor((y - self.origin[1]) / self.resolution)),
                int(math.floor((x - self.origin[0]) / self.resolution)))

    def is_free(self, x, y):
        r, c = self.index(x, y)
        return 0 <= r < self.cells and 0 <= c < self.cells and bool(self.free[r, c])

    def trace(self, x, y, yaw, ranges, angle_min, angle_inc, range_min, free_range):
        '''Mark cells along each ray as free: up to one cell before a hit, or up to free_range.'''
        ranges = np.asarray(ranges, dtype=float)
        angles = yaw + angle_min + angle_inc * np.arange(len(ranges))
        valid = ~np.isnan(ranges) & ~((ranges < range_min) & np.isfinite(ranges)) & (ranges != -np.inf)
        hit = np.isfinite(ranges) & (ranges < free_range)
        ends = np.where(hit, ranges - self.resolution, free_range)
        ends = np.where(valid, np.maximum(ends, 0.0), 0.0)
        step = self.resolution / 2.0
        t = np.arange(0.0, free_range + step, step)                       # samples along a ray
        t = np.minimum(t[None, :], ends[:, None])                         # clip each ray at its end
        xs = x + t * np.cos(angles)[:, None]
        ys = y + t * np.sin(angles)[:, None]
        rows = np.floor((ys - self.origin[1]) / self.resolution).astype(int).ravel()
        cols = np.floor((xs - self.origin[0]) / self.resolution).astype(int).ravel()
        inside = (rows >= 0) & (rows < self.cells) & (cols >= 0) & (cols < self.cells)
        self.free[rows[inside], cols[inside]] = True


def merge_maps(slam, slam_origin, resolution, canvas):
    '''SLAM grid (rows = y, cols = x, yaw 0) grown with canvas free cells; returns (data, origin).

    The result stays aligned to the SLAM grid. Cells the SLAM map knows keep their value; free
    canvas cells only fill SLAM-unknown or outside cells.
    '''
    rows, cols = np.nonzero(canvas.free)
    if len(rows) == 0:
        return slam, slam_origin
    sox, soy = slam_origin
    cx = canvas.origin[0] + (cols + 0.5) * canvas.resolution             # free cell centres
    cy = canvas.origin[1] + (rows + 0.5) * canvas.resolution
    fc = np.floor((cx - sox) / resolution).astype(int)                     # in SLAM grid indices
    fr = np.floor((cy - soy) / resolution).astype(int)
    h, w = slam.shape
    r0, c0 = min(0, fr.min()), min(0, fc.min())
    r1, c1 = max(h, fr.max() + 1), max(w, fc.max() + 1)
    out = np.full((r1 - r0, c1 - c0), -1, dtype=np.int8)
    out[fr - r0, fc - c0] = 0
    known = slam != -1
    out[-r0:-r0 + h, -c0:-c0 + w][known] = slam[known]
    return out, (sox + c0 * resolution, soy + r0 * resolution)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class FreeSpaceMap(Node):
        def __init__(self):
            super().__init__('free_space_map')
            self.declare_parameter('free_range', 1.9)       # [m] = SLAM max_laser_range
            self.declare_parameter('canvas_size', 40.0)     # [m]
            self.declare_parameter('publish_period', 1.0)   # [s]
            self.free_range = float(self.get_parameter('free_range').value)
            self.canvas_size = float(self.get_parameter('canvas_size').value)
            self.canvas = None
            self.slam = None
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.pub = self.create_publisher(OccupancyGrid, '/map_nav', latched)
            self.create_subscription(OccupancyGrid, '/map', self.map_callback, latched)
            self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
            self.create_timer(float(self.get_parameter('publish_period').value), self.publish)

        def map_callback(self, msg):
            self.slam = msg
            if self.canvas is None:
                self.canvas = FreeCanvas(self.canvas_size, msg.info.resolution)

        def scan_callback(self, scan):
            if self.canvas is None:
                return
            stamp = Time.from_msg(scan.header.stamp)
            if not self.tf_buffer.can_transform('map', scan.header.frame_id, stamp):
                return
            tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id, stamp).transform
            q = tf.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.canvas.trace(tf.translation.x, tf.translation.y, yaw, scan.ranges,
                              scan.angle_min, scan.angle_increment, scan.range_min,
                              min(self.free_range, scan.range_max))

        def publish(self):
            if self.slam is None or self.canvas is None:
                return
            info = self.slam.info
            slam = np.array(self.slam.data, dtype=np.int8).reshape(info.height, info.width)
            data, origin = merge_maps(slam, (info.origin.position.x, info.origin.position.y),
                                      info.resolution, self.canvas)
            msg = OccupancyGrid()
            msg.header.frame_id = self.slam.header.frame_id
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.info = info
            msg.info.height, msg.info.width = data.shape
            msg.info.origin.position.x, msg.info.origin.position.y = float(origin[0]), float(origin[1])
            msg.data = data.ravel().tolist()
            self.pub.publish(msg)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FreeSpaceMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
