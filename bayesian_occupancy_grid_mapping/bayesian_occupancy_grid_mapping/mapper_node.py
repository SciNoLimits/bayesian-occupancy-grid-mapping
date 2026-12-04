import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid


class BayesianMapperNode(Node):
    def __init__(self):
        super().__init__("bayesian_mapper_node")

        self.resolution = 0.05
        self.width_m = 10.0
        self.height_m = 10.0
        self.cols = int(self.width_m / self.resolution)
        self.rows = int(self.height_m / self.resolution)
        self.origin_x = -self.width_m / 2.0
        self.origin_y = -self.height_m / 2.0

        # Prior and inverse sensor model probabilities
        p_prior = 0.5
        p_occ = 0.9
        p_free = 0.3

        # Precompute log-odds constants: l(p) = log(p / (1 - p))
        self.l_0 = np.log(p_prior / (1 - p_prior))
        self.l_occ = np.log(p_occ / (1 - p_occ))
        self.l_free = np.log(p_free / (1 - p_free))

        self.l_min, self.l_max = -5.0, 5.0

        self.log_odds = np.full(
            shape=(self.rows, self.cols), 
            fill_value=self.l_0,
            dtype=np.float64
        )
        
        self.latest_pose = None
        self.scan_angles = None
        
        # Subscription to LaserScan and Odometry topics
        self.odom_sub = self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            10
        )
        
        self.scan_sub = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            10
        )
        
        # Publisher for the occupancy grid map
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", 10)
        self.timer = self.create_timer(0.5, self.publish_map)
        
        self.get_logger().info(
            "Bayesian Mapper Node has been started."
        )
        
        
    def odom_callback(self, msg: Odometry):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        yaw = np.arctan2(
            2.0 * (qw * qz + qx * qy), 
            1.0 - 2.0 * (qy * qy + qz * qz)
        )
        self.latest_pose = (px, py, yaw)
        
    
    def scan_callback(self, msg: LaserScan):
        if self.latest_pose is None:
            self.get_logger().warn(
                "No odometry data received yet. Skipping scan update."
            )
            return
        
        if self.scan_angles is None:
            self.scan_angles = (
                msg.angle_min
                + np.arange(len(msg.ranges)) 
                * msg.angle_increment
            )
        
        x, y, theta = self.latest_pose
        # Convert robot world position to grid indices
        robot_gx = np.floor((x - self.origin_x) / self.resolution)
        robot_gy = np.floor((y - self.origin_y) / self.resolution)
        
        for r, alpha in zip(msg.ranges, self.scan_angles):
            # Filter out invalid range measurements
            if np.isnan(r) or r < msg.range_min:
                continue
            
            # Check max-range condition
            if np.isinf(r) or r >= msg.range_max:
                effective_r = msg.range_max
                hit_obstacle = False
            else:
                effective_r = r
                hit_obstacle = True
            
             # Project the beam endpoint in world frame
            global_angle = theta + alpha
            x_hit = x + effective_r * np.cos(global_angle)
            y_hit = y + effective_r * np.sin(global_angle)
            
            # Convert the endpoint to grid indices
            hit_gx = np.floor((x_hit - self.origin_x) / self.resolution)
            hit_gy = np.floor((y_hit - self.origin_y) / self.resolution)
            
            # Bresenham's line algorithm
            x0, y0 = int(robot_gx), int(robot_gy)
            x1, y1 = int(hit_gx), int(hit_gy)
            dx = abs(x1 - x0)
            dy = abs(y1 - y0)
            sx = 1 if x0 < x1 else -1
            sy = 1 if y0 < y1 else -1
            err = dx - dy
            
            while True:
                if x0 == x1 and y0 == y1:
                    break
                
                if 0 <= x0 < self.cols and 0 <= y0 < self.rows:
                    self.log_odds[y0, x0] += self.l_free - self.l_0
                    
                e2 = 2 * err
                if e2 > -dy:
                    err -= dy
                    x0 += sx
                if e2 < dx:
                    err += dx
                    y0 += sy
                    
            # Update endpoint cell as OCCUPIED (only if an obstacle was hit)
            if hit_obstacle and (0 <= hit_gx < self.cols and 0 <= hit_gy < self.rows):
                self.log_odds[int(hit_gy), int(hit_gx)] += self.l_occ - self.l_0
        
        # Clip log-odds values after processing the scan
        np.clip(self.log_odds, self.l_min, self.l_max, out=self.log_odds)
    
    
    def publish_map(self):
        # Convert log-odds to occupancy probabilities [0, 1]
        prob_map = 1 - 1 / (1 + np.exp(self.log_odds))
        
        # Format for ROS OccupancyGrid: -1 (unknown), 0..100 (probability)
        ros_grid = np.full(prob_map.shape, -1, dtype=np.int8)
        known_mask = (self.log_odds != self.l_0)
        ros_grid[known_mask] = (prob_map[known_mask] * 100).astype(np.int8)
        
        # Create OccupancyGrid message
        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.header.frame_id = "odom"
        grid_msg.info.resolution = self.resolution
        grid_msg.info.width = self.cols
        grid_msg.info.height = self.rows
        grid_msg.info.origin.position.x = self.origin_x
        grid_msg.info.origin.position.y = self.origin_y
        grid_msg.info.origin.position.z = 0.0
        grid_msg.info.origin.orientation.w = 1.0
        
        # Flatten 2D row-major array into 1D list
        grid_msg.data = ros_grid.flatten().tolist()
        self.map_pub.publish(grid_msg)
        
        
def main(args=None):
    rclpy.init(args=args)
    node = BayesianMapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()