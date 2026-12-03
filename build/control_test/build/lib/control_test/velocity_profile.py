import math

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Float32


# ============================================================
# VELOCITY PROFILER CLASS
# ============================================================

class VelocityProfiler:

    def __init__(
        self,
        max_speed=4.0,
        max_lateral_acceleration=2.0,
        max_acceleration=1.5,
        max_braking=2.0
    ):

        self.max_speed = max_speed
        self.max_lateral_acceleration = max_lateral_acceleration
        self.max_acceleration = max_acceleration
        self.max_braking = max_braking

    # --------------------------------------------------------
    # Calculate distance between two points
    # --------------------------------------------------------

    def distance(self, p1, p2):

        return math.sqrt(
            (p2[0] - p1[0]) ** 2 +
            (p2[1] - p1[1]) ** 2
        )

    # --------------------------------------------------------
    # Calculate curvature using three points
    # --------------------------------------------------------

    def calculate_curvature(self, p1, p2, p3):

        a = self.distance(p1, p2)
        b = self.distance(p2, p3)
        c = self.distance(p1, p3)

        denominator = a * b * c

        if denominator < 1e-6:
            return 0.0

        cross = (
            (p2[0] - p1[0]) * (p3[1] - p1[1]) -
            (p2[1] - p1[1]) * (p3[0] - p1[0])
        )

        curvature = (2.0 * cross) / denominator

        return abs(curvature)

    # --------------------------------------------------------
    # Calculate curvature for all path points
    # --------------------------------------------------------

    def calculate_path_curvatures(self, points):

        n = len(points)

        if n < 3:
            return [0.0] * n

        curvatures = [0.0] * n

        for i in range(1, n - 1):

            curvatures[i] = self.calculate_curvature(
                points[i - 1],
                points[i],
                points[i + 1]
            )

        curvatures[0] = curvatures[1]
        curvatures[-1] = curvatures[-2]

        return curvatures

    # --------------------------------------------------------
    # Calculate cornering velocity
    # --------------------------------------------------------

    def calculate_cornering_velocity(self, curvature):

        if curvature < 1e-6:
            return self.max_speed

        velocity = math.sqrt(
            self.max_lateral_acceleration / curvature
        )

        return min(velocity, self.max_speed)

    # --------------------------------------------------------
    # Calculate distances between consecutive path points
    # --------------------------------------------------------

    def calculate_segment_distances(self, points):

        distances = []

        for i in range(len(points) - 1):

            ds = self.distance(points[i], points[i + 1])

            distances.append(ds)

        return distances

    # --------------------------------------------------------
    # Calculate complete velocity profile
    # --------------------------------------------------------

    def generate_velocity_profile(self, points):

        n = len(points)

        if n == 0:
            return []

        if n == 1:
            return [0.0]

        # Step 1: Calculate curvature

        curvatures = self.calculate_path_curvatures(points)

        # Step 2: Calculate cornering velocity

        velocities = []

        for curvature in curvatures:

            velocity = self.calculate_cornering_velocity(curvature)

            velocities.append(velocity)

        # Step 3: Calculate distances

        distances = self.calculate_segment_distances(points)

        # Step 4: Backward pass (Braking constraint)

        for i in range(n - 2, -1, -1):

            ds = distances[i]

            max_allowed_velocity = math.sqrt(
                velocities[i + 1] ** 2 +
                2.0 * self.max_braking * ds
            )

            velocities[i] = min(
                velocities[i],
                max_allowed_velocity
            )

        # Step 5: Forward pass (Acceleration constraint)

        for i in range(1, n):

            ds = distances[i - 1]

            max_allowed_velocity = math.sqrt(
                velocities[i - 1] ** 2 +
                2.0 * self.max_acceleration * ds
            )

            velocities[i] = min(
                velocities[i],
                max_allowed_velocity
            )

        return velocities


# ============================================================
# ROS2 VELOCITY PROFILER NODE
# ============================================================

class VelocityProfilerNode(Node):

    def __init__(self):

        super().__init__('velocity_profiler')

        # ----------------------------------------------------
        # Parameters
        # ----------------------------------------------------

        self.declare_parameter('max_speed', 4.0)
        self.declare_parameter('max_lateral_acceleration', 2.0)
        self.declare_parameter('max_acceleration', 1.5)
        self.declare_parameter('max_braking', 2.0)

        max_speed = self.get_parameter(
            'max_speed'
        ).value

        max_lateral_acceleration = self.get_parameter(
            'max_lateral_acceleration'
        ).value

        max_acceleration = self.get_parameter(
            'max_acceleration'
        ).value

        max_braking = self.get_parameter(
            'max_braking'
        ).value

        # ----------------------------------------------------
        # Create Velocity Profiler
        # ----------------------------------------------------

        self.profiler = VelocityProfiler(
            max_speed=max_speed,
            max_lateral_acceleration=max_lateral_acceleration,
            max_acceleration=max_acceleration,
            max_braking=max_braking
        )

        # ----------------------------------------------------
        # Stored data
        # ----------------------------------------------------

        self.path_points = []
        self.velocity_profile = []

        self.current_x = None
        self.current_y = None

        # ----------------------------------------------------
        # Subscribers
        # ----------------------------------------------------

        self.path_sub = self.create_subscription(
            Path,
            '/path',
            self.path_callback,
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/state',
            self.odom_callback,
            10
        )

        # ----------------------------------------------------
        # Publisher
        # ----------------------------------------------------

        self.target_velocity_pub = self.create_publisher(
            Float32,
            '/target_velocity',
            10
        )

        self.get_logger().info(
            'Velocity Profiler Node Started'
        )

        self.get_logger().info(
            'Waiting for path and odometry ...'
        )

    # ========================================================
    # PATH CALLBACK
    # ========================================================

    def path_callback(self, msg):

        self.path_points = []

        # Extract x and y coordinates from Path

        for pose in msg.poses:

            x = pose.pose.position.x
            y = pose.pose.position.y

            self.path_points.append((x, y))

        if len(self.path_points) < 2:

            self.get_logger().warn(
                'Path has insufficient points'
            )

            self.velocity_profile = []

            return

        # Calculate velocity profile

        self.velocity_profile = (
            self.profiler.generate_velocity_profile(
                self.path_points
            )
        )

        self.get_logger().info(
            f'Velocity profile calculated for '
            f'{len(self.velocity_profile)} points'
        )

        # If odometry was received before the path,
        # calculate target velocity now.

        self.publish_target_velocity()

    # ========================================================
    # ODOM CALLBACK
    # ========================================================

    def odom_callback(self, msg):

        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        # Select target velocity using current vehicle position

        self.publish_target_velocity()

    # ========================================================
    # FIND NEAREST PATH POINT
    # ========================================================

    def find_nearest_point(self):

        if not self.path_points:
            return None

        min_distance = float('inf')
        nearest_index = 0

        for i, point in enumerate(self.path_points):

            dx = point[0] - self.current_x
            dy = point[1] - self.current_y

            distance = math.sqrt(dx ** 2 + dy ** 2)

            if distance < min_distance:

                min_distance = distance
                nearest_index = i

        return nearest_index

    # ========================================================
    # PUBLISH CURRENT TARGET VELOCITY
    # ========================================================

    def publish_target_velocity(self):

        # Check that both Path and Odometry are available

        if not self.path_points:
            return

        if not self.velocity_profile:
            return

        if self.current_x is None or self.current_y is None:
            return

        # Find nearest point to the vehicle

        nearest_index = self.find_nearest_point()

        if nearest_index is None:
            return

        # Select corresponding velocity

        target_velocity = self.velocity_profile[nearest_index]

        # Publish scalar target velocity

        msg = Float32()

        msg.data = float(target_velocity)

        self.target_velocity_pub.publish(msg)


# ============================================================
# MAIN
# ============================================================

def main(args=None):

    rclpy.init(args=args)

    node = VelocityProfilerNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()
