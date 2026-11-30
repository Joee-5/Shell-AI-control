import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import math
import numpy as np
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry, Path
from tf2_ros import Buffer, TransformException, TransformListener

# ==============================================================================
# TUNABLE PARAMETERS
# ==============================================================================
WHEELBASE = 1.8           #
MAX_STEER_DEG = 20.0      #
CRUISE_VELOCITY = 4.0     #
K_LD = 0.7                
LD_MIN = 1.6              
LD_MAX = 5.8              # Added variable
STOP_DIST = 15.0         
GOAL_TOLERANCE = 0.1
DECEL_RATE = 0.5    
# ==============================================================================

class SprintPurePursuitNode(Node):
    def __init__(self):
        super().__init__('pure_node')
        self.x, self.y, self.yaw, self.v = 0.0, 0.0, 0.0, 0.0
        self.waypoints, self.last_idx = [], 0
        self.path_xy = np.empty((0, 2))
        self.path_distances = np.empty(0)
        self.use_gazebo = self.declare_parameter('use_gazebo', False).value
        if self.use_gazebo:
            self.odom_frames = None
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10, durability=DurabilityPolicy.VOLATILE)
        self.steer_pub = self.create_publisher(Float32, '/steer', qos)
        self.target_vel_pub = self.create_publisher(Float32, '/target_velocity', qos)
        
        self.create_subscription(Odometry, '/state', self.state_cb, qos)
        self.create_subscription(Path, '/path', self.path_cb, qos)
        self.create_timer(0.1, self.control_loop)

        self.stop_signal = False
        self.create_subscription(Float32,'/stop_signal', self.stop_cb, qos)
        self.get_logger().info("Stopping at Final Point.")

    def state_cb(self, msg):
        self.x, self.y = msg.pose.pose.position.x, msg.pose.pose.position.y
        self.v = msg.twist.twist.linear.x
        if self.use_gazebo:
            self.odom_frames = (msg.header.frame_id, msg.child_frame_id)
        else:
            self.update_yaw(msg.pose.pose.orientation)

    def update_yaw(self, q):
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def path_cb(self, msg): 
        self.waypoints = msg.poses
        points = np.array([
            (pose.pose.position.x, pose.pose.position.y) for pose in msg.poses
        ], dtype=float).reshape(-1, 2)
        if np.array_equal(points, self.path_xy):
            return
        self.path_xy = points
        self.last_idx = 0
        segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        self.path_distances = np.concatenate(([0.0], np.cumsum(segment_lengths)))

    def lookahead_target(self, lookahead):
        if len(self.path_xy) == 1:
            target = self.path_xy[0]
            return target, math.hypot(target[0] - self.x, target[1] - self.y)

        starts = self.path_xy[self.last_idx:-1]
        segments = self.path_xy[self.last_idx + 1:] - starts
        offsets = np.array([self.x, self.y]) - starts
        lengths_squared = np.sum(segments * segments, axis=1)
        fractions = np.divide(
            np.sum(offsets * segments, axis=1),
            lengths_squared,
            out=np.zeros(len(segments)),
            where=lengths_squared > 0.0,
        ).clip(0.0, 1.0)
        projections = starts + fractions[:, None] * segments
        nearest = int(np.argmin(np.sum((projections - [self.x, self.y]) ** 2, axis=1)))
        self.last_idx += nearest
        segment_start, segment_end = self.path_distances[self.last_idx:self.last_idx + 2]
        progress = segment_start + fractions[nearest] * (segment_end - segment_start)
        target_distance = progress + lookahead
        target = [
            np.interp(target_distance, self.path_distances, coordinate)
            for coordinate in self.path_xy.T
        ]
        return target, max(0.0, self.path_distances[-1] - progress)

    def stop_cb(self, msg):
        self.stop_signal = bool(msg.data)  # True if data != 0
        if self.stop_signal:
            self.get_logger().info("Stop signal received!")


    def control_loop(self):
        if not self.waypoints: return
        if self.use_gazebo:
            if not self.odom_frames or not all(self.odom_frames):
                return
            odom_frame, base_frame = self.odom_frames
            try:
                transform = self.tf_buffer.lookup_transform(odom_frame, base_frame, Time())
            except TransformException:
                return
            self.update_yaw(transform.transform.rotation)
        
        # 1. Adaptive Lookahead
        ld = np.clip(K_LD * self.v, LD_MIN, LD_MAX)

        # 2. Find target point
        (target_x, target_y), remaining = self.lookahead_target(ld)

        # 3. Sprint Stopping Logic
        if self.stop_signal:
            target_vel = max(self.v - DECEL_RATE * 0.1, 0.0)

        if remaining < GOAL_TOLERANCE:
            target_vel = 0.0
        elif remaining < STOP_DIST:
            target_vel = max(math.sqrt(remaining / STOP_DIST) * CRUISE_VELOCITY, 0.2)
        else:
            target_vel = CRUISE_VELOCITY
        
        # 4. Steering Calculation
        dx, dy = target_x - self.x, target_y - self.y
        local_y = -dx * math.sin(self.yaw) + dy * math.cos(self.yaw)
        steer_rad = math.atan2(2.0 * WHEELBASE * local_y, dx**2 + dy**2)
        final_steer = np.clip(math.degrees(steer_rad), -MAX_STEER_DEG, MAX_STEER_DEG)
        
        self.steer_pub.publish(Float32(data=float(final_steer)))
        self.target_vel_pub.publish(Float32(data=float(target_vel)))

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(SprintPurePursuitNode())
    rclpy.shutdown()
