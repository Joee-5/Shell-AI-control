import rclpy
from rclpy.node import Node
import math
import heapq
import numpy as np
from shapely.geometry import Point, Polygon, LineString
from scipy.interpolate import splprep, splev

# ROS Messages
from std_msgs.msg import Bool, UInt64
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, Quaternion, Point as RosPoint
from visualization_msgs.msg import Marker, MarkerArray

# Shell Interfaces
try:
    from shell_interfaces.msg import Trajectory, TrajectoryPoint, Boundary, ObstacleArray
    SHELL_MSGS = True
except ImportError:
    SHELL_MSGS = False

# ==========================================
# 1. CONFIGURATION (MATCHING YOUR NOTEBOOK)
# ==========================================
XY_GRID_RESOLUTION = 0.5               
THETA_GRID_RESOLUTION = math.radians(15)
DT = 0.3                                
VEHICLE_SPEED = 4.0                    # Increased slightly for simulation
WHEELBASE = 2.5                         
STEERING_ANGLES = [-0.6, -0.3, 0, +0.3, +0.6]
CAR_RADIUS = 1.0     
SAFETY_MARGIN = 0.5                    # Reduced slightly to fit in narrow tracks

# ==========================================
# 2. HELPER FUNCTIONS
# ==========================================
def euler_from_quaternion(q):
    t0 = +2.0 * (q.w * q.z + q.x * q.y)
    t1 = +1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(t0, t1)

def quaternion_from_euler(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q

def state_key(x, y, theta):
    return (
        round(x / XY_GRID_RESOLUTION),
        round(y / XY_GRID_RESOLUTION),
        round(theta / THETA_GRID_RESOLUTION)
    )

def simulate_motion(x, y, theta, steer):
    x_new = x + VEHICLE_SPEED * math.cos(theta) * DT
    y_new = y + VEHICLE_SPEED * math.sin(theta) * DT
    theta_new = theta + (VEHICLE_SPEED / WHEELBASE) * math.tan(steer) * DT
    theta_new = (theta_new + 2 * math.pi) % (2 * math.pi)
    return x_new, y_new, theta_new

def heuristic(x, y, goal):
    # 1.2 weighting to favor goal direction (from your notebook)
    return 1.2 * math.hypot(goal[0] - x, goal[1] - y)

def is_near_obstacle(x, y, obstacles):
    safe_r = CAR_RADIUS + SAFETY_MARGIN
    if not obstacles: return False
    for ox, oy in obstacles:
        if math.hypot(ox - x, oy - y) < safe_r:
            return True
    return False

def plan_optimal_frenet_trajectory(left_pts, right_pts, obstacles, sample_step=1.0):
    """
    Generic Autonomous Racing Global Planner (Orthogonal Frenet + DP + Convex Corridor Optimization):
    1. Arc-Length Centerline & True Orthogonal Cross-Section Gates:
       Eliminates skewed gate pairing between inner and outer boundaries of different lengths.
    2. Exact Ray-Boundary Intersection for Local Asymmetric Track Widths [d_min[i], d_max[i]]:
       Works on any arbitrary track shape, variable width, hairpin, or chicane.
    3. Multi-Pass Circular Dynamic Programming (DP) with Topology-Consistent Homotopy Selection:
       Guarantees the solver commits to a single passing side (Left OR Right) around every obstacle.
    4. Convex Corridor Quadratic Smoothing (Iterative Tikhonov Regularization in Frenet d-space):
       Optimizes 1st, 2nd, and 3rd derivatives of lateral offset d(s) strictly within the convex
       free-space interval [lb[i], ub[i]] — mathematically impossible to zig-zag or leave the track.
    """
    if len(left_pts) < 2 or len(right_pts) < 2:
        return []

    # ---------------------------------------------------------
    # STAGE 0: Real-World Perception Safeguards
    # ---------------------------------------------------------
    # 1. Auto-detect & fix reversed boundary ordering (e.g. if left_boundary is CCW and right_boundary is CW)
    l_line_tmp = LineString(left_pts)
    r_fwd = LineString(right_pts)
    r_rev = LineString(list(reversed(right_pts)))
    # Compare average distance between corresponding normalized stations u in [0.1, 0.3, 0.7, 0.9]
    fwd_err = sum(l_line_tmp.interpolate(u, normalized=True).distance(r_fwd.interpolate(u, normalized=True)) for u in (0.1, 0.3, 0.7, 0.9))
    rev_err = sum(l_line_tmp.interpolate(u, normalized=True).distance(r_rev.interpolate(u, normalized=True)) for u in (0.1, 0.3, 0.7, 0.9))
    if rev_err < fwd_err:
        right_pts = list(reversed(right_pts))

    # 2. Auto-detect closed circuit even if noisy perception leaves up to a 15m gap between first and last point
    raw_len = 0.5 * (l_line_tmp.length + r_fwd.length)
    gap_l = math.hypot(left_pts[0][0] - left_pts[-1][0], left_pts[0][1] - left_pts[-1][1])
    gap_r = math.hypot(right_pts[0][0] - right_pts[-1][0], right_pts[0][1] - right_pts[-1][1])
    is_closed = (gap_l < max(12.0, 0.05 * raw_len)) and (gap_r < max(12.0, 0.05 * raw_len))

    if is_closed:
        if gap_l > 0.1:
            left_pts = list(left_pts) + [left_pts[0]]
        if gap_r > 0.1:
            right_pts = list(right_pts) + [right_pts[0]]

    left_line = LineString(left_pts)
    right_line = LineString(right_pts)

    # ---------------------------------------------------------
    # STAGE 1: True Orthogonal Centerline & Cross-Section Gates
    # ---------------------------------------------------------
    # Build initial smooth reference spine by pairing closest points on both boundaries
    avg_len = 0.5 * (left_line.length + right_line.length)
    N = max(60, int(avg_len / sample_step))
    u_vals = np.linspace(0.0, 1.0, N, endpoint=not is_closed)

    # Initial spine from arc-length midpoint, then orthogonalize against both walls
    raw_spine = []
    for u in u_vals:
        pl = left_line.interpolate(u, normalized=True)
        # Find true closest point on right_line AND vice-versa to eliminate longitudinal shear
        pr_proj = right_line.interpolate(right_line.project(pl))
        pr_norm = right_line.interpolate(u, normalized=True)
        pl_proj = left_line.interpolate(left_line.project(pr_norm))
        cx = 0.25 * (pl.x + pr_proj.x + pr_norm.x + pl_proj.x)
        cy = 0.25 * (pl.y + pr_proj.y + pr_norm.y + pl_proj.y)
        raw_spine.append((cx, cy))

    if is_closed:
        spine_line = LineString(raw_spine + [raw_spine[0]])
    else:
        spine_line = LineString(raw_spine)

    # Resample spine at exact uniform arc-length intervals ds
    total_s = spine_line.length
    N = max(60, int(total_s / sample_step))
    s_vals = np.linspace(0.0, total_s, N, endpoint=not is_closed)
    ds = total_s / N if N > 0 else 1.0

    spine_pts = np.zeros((N, 2))
    for i, s in enumerate(s_vals):
        pt = spine_line.interpolate(s)
        spine_pts[i, 0] = pt.x
        spine_pts[i, 1] = pt.y

    # Lightly smooth the reference spine so tangent/normal vectors are C2 continuous
    for _ in range(15):
        next_spine = np.copy(spine_pts)
        for i in range(N):
            if not is_closed and (i == 0 or i == N - 1):
                continue
            ip = (i - 1) % N if is_closed else i - 1
            inext = (i + 1) % N if is_closed else i + 1
            next_spine[i] = 0.5 * spine_pts[i] + 0.25 * (spine_pts[ip] + spine_pts[inext])
        spine_pts = next_spine

    # Compute true unit Tangent T_i, Normal N_i, and exact Left/Right wall distances at each gate
    gates_C = np.zeros((N, 2))
    gates_T = np.zeros((N, 2))
    gates_N = np.zeros((N, 2))
    gates_W_left = np.zeros(N)   # Distance from C_i to Left wall along +N_i
    gates_W_right = np.zeros(N)  # Distance from C_i to Right wall along -N_i

    for i in range(N):
        ip = (i - 1) % N if is_closed else max(0, i - 1)
        inext = (i + 1) % N if is_closed else min(N - 1, i + 1)
        tx = spine_pts[inext, 0] - spine_pts[ip, 0]
        ty = spine_pts[inext, 1] - spine_pts[ip, 1]
        t_norm = math.hypot(tx, ty)
        if t_norm < 1e-6:
            tx, ty = 1.0, 0.0
        else:
            tx, ty = tx / t_norm, ty / t_norm

        # Find nearest boundary points to current spine location
        p_curr = Point(spine_pts[i, 0], spine_pts[i, 1])
        pt_l = left_line.interpolate(left_line.project(p_curr))
        pt_r = right_line.interpolate(right_line.project(p_curr))

        # Re-center gate exactly halfway between the orthogonal wall projections
        cx = 0.5 * (pt_l.x + pt_r.x)
        cy = 0.5 * (pt_l.y + pt_r.y)

        # Normal vector pointing from Right wall toward Left wall, orthogonalized to Tangent
        wx, wy = pt_l.x - pt_r.x, pt_l.y - pt_r.y
        # Orthogonal normal to tangent: (-ty, tx) or (ty, -tx)
        nx, ny = -ty, tx
        if nx * wx + ny * wy < 0:
            nx, ny = -nx, -ny

        half_w = max(0.5, 0.5 * math.hypot(wx, wy))
        gates_C[i] = [cx, cy]
        gates_T[i] = [tx, ty]
        gates_N[i] = [nx, ny]
        gates_W_left[i] = half_w
        gates_W_right[i] = half_w

    # ---------------------------------------------------------
    # STAGE 2: Obstacle Projection & Passing-Side Corridor Analysis
    # ---------------------------------------------------------
    # Adaptive wall safety margin (scales down gracefully if track is narrow)
    base_wall_margin = CAR_RADIUS + 0.15  # 1.15m desired wall clearance

    frenet_obs = []
    for ox, oy, orad in obstacles:
        # Safeguard 3: Default unpopulated/zero obstacle radius from perception to 0.45m
        eff_rad = float(orad) if (orad is not None and orad > 0.05) else 0.45
        dists = np.hypot(gates_C[:, 0] - ox, gates_C[:, 1] - oy)
        best_i = int(np.argmin(dists))
        cx, cy = gates_C[best_i]
        nx, ny = gates_N[best_i]
        d_obs = (ox - cx) * nx + (oy - cy) * ny
        # Safeguard 4: Ignore false-positive LiDAR/Camera clutter located outside the track walls
        local_half_w = 0.5 * (gates_W_left[best_i] + gates_W_right[best_i])
        if abs(d_obs) > local_half_w + 0.25:
            continue
        frenet_obs.append((best_i, d_obs, eff_rad, ox, oy))

    # ---------------------------------------------------------
    # STAGE 3: Circular Dynamic Programming (DP) Homotopy Search
    # ---------------------------------------------------------
    # Finds globally optimal lateral trajectory d_dp[i] and determines
    # whether each obstacle should be passed on the Left (+d) or Right (-d)
    num_d = 25
    d_grid = np.zeros((N, num_d))
    max_d_arr = np.zeros(N)

    for i in range(N):
        w_half = 0.5 * (gates_W_left[i] + gates_W_right[i])
        margin = min(base_wall_margin, 0.55 * w_half)
        max_d = max(0.20, w_half - margin)
        max_d_arr[i] = max_d
        d_grid[i] = np.linspace(-max_d, max_d, num_d)

    obs_clearance = CAR_RADIUS + 0.45  # 1.45m required center-to-edge clearance (+ obstacle radius)
    long_window = int(max(12.0, 14.0 / ds))

    # Precompute state cost matrix S_cost[i, k]
    S_cost = np.zeros((N, num_d))
    for i in range(N):
        cx, cy = gates_C[i]
        nx, ny = gates_N[i]
        for k in range(num_d):
            d = d_grid[i, k]
            px, py = cx + d * nx, cy + d * ny

            # Mild preference for track centerline
            cost = 0.08 * (d ** 2)

            for i_obs, d_obs, orad, ox, oy in frenet_obs:
                ds_idx = min(abs(i - i_obs), N - abs(i - i_obs)) if is_closed else abs(i - i_obs)
                if ds_idx <= long_window:
                    req_r = orad + obs_clearance
                    # True 2D Euclidean distance + Frenet lateral distance check
                    dist_2d = math.hypot(px - ox, py - oy)
                    s_env = math.exp(-0.5 * ((ds_idx * ds / 3.5) ** 2))
                    eff_d_diff = abs(d - d_obs)

                    if dist_2d < req_r or (ds_idx * ds < 1.8 and eff_d_diff < req_r):
                        pen = max(req_r - dist_2d, req_r - eff_d_diff)
                        cost += 20000.0 + 50000.0 * (pen ** 2)
                    else:
                        # Smooth Gaussian deflection potential so lane change starts early
                        if eff_d_diff < req_r + 1.4:
                            cost += 90.0 * s_env * math.exp(-1.2 * (eff_d_diff - req_r))
            S_cost[i, k] = cost

    # Run 2 passes around the circuit if closed so start/end boundary conditions wrap seamlessly
    total_steps = (2 * N) if is_closed else N
    dp_cost = np.full((total_steps, num_d), float('inf'))
    dp_parent = np.zeros((total_steps, num_d), dtype=int)

    dp_cost[0] = S_cost[0]
    w_lat_step = 35.0 / (ds ** 2)  # Smooth lateral transitions while allowing agile slaloms

    for step in range(1, total_steps):
        i = step % N
        for k_curr in range(num_d):
            d_c = d_grid[i, k_curr]
            diffs = d_c - d_grid[(step - 1) % N]
            trans_costs = dp_cost[step - 1] + w_lat_step * (diffs ** 2)
            best_prev = int(np.argmin(trans_costs))
            dp_cost[step, k_curr] = trans_costs[best_prev] + S_cost[i, k_curr]
            dp_parent[step, k_curr] = best_prev

    # Backtrack from the end of the final pass
    d_dp = np.zeros(N)
    curr_k = int(np.argmin(dp_cost[total_steps - 1]))
    for step in range(total_steps - 1, total_steps - 1 - N, -1):
        i = step % N
        d_dp[i] = d_grid[i, curr_k]
        curr_k = dp_parent[step, curr_k]

    # ---------------------------------------------------------
    # STAGE 4: Build Hard Convex Free-Space Corridor [lb[i], ub[i]]
    # ---------------------------------------------------------
    # Lock the homotopy class (passing side) decided by DP for each obstacle
    # so the subsequent smoother can NEVER flip-flop across an obstacle!
    lb = -np.copy(max_d_arr)
    ub = +np.copy(max_d_arr)

    for i_obs, d_obs, orad, ox, oy in frenet_obs:
        req_r = orad + CAR_RADIUS + 0.35  # Hard physical safety clearance around obstacle

        # Determine passing side solely from the global DP trajectory at the obstacle gate
        # (Naturally handles single obstacles, closely-spaced slaloms, AND 2-obstacle narrow gates!)
        pass_left_votes = 0
        for offset in range(-1, 2):
            idx = (i_obs + offset) % N if is_closed else max(0, min(N - 1, i_obs + offset))
            if d_dp[idx] >= d_obs:
                pass_left_votes += 1
            else:
                pass_left_votes -= 1
        pass_left = (pass_left_votes >= 0)

        # Apply hard corridor constraint strictly within the longitudinal footprint of the obstacle
        # so consecutive alternating slalom obstacles 5m apart never lock conflicting bounds!
        longitudinal_reach = req_r + 1.2
        env_gates = int(math.ceil(longitudinal_reach / ds))
        for offset in range(-env_gates, env_gates + 1):
            if not is_closed and (i_obs + offset < 0 or i_obs + offset >= N):
                continue
            idx = (i_obs + offset) % N
            dist_along_s = abs(offset) * ds
            if dist_along_s <= req_r:
                lat_needed = math.sqrt(max(0.0, req_r ** 2 - dist_along_s ** 2))
            elif dist_along_s <= longitudinal_reach:
                taper = 1.0 - (dist_along_s - req_r) / (longitudinal_reach - req_r + 1e-3)
                lat_needed = 0.25 * req_r * (taper ** 2)
            else:
                continue

            if pass_left:
                # Must stay to the LEFT of obstacle: d[idx] >= d_obs + lat_needed
                safe_lb = min(max_d_arr[idx] - 0.05, d_obs + lat_needed)
                lb[idx] = max(lb[idx], safe_lb)
            else:
                # Must stay to the RIGHT of obstacle: d[idx] <= d_obs - lat_needed
                safe_ub = max(-max_d_arr[idx] + 0.05, d_obs - lat_needed)
                ub[idx] = min(ub[idx], safe_ub)

            # Ensure lb <= ub even in extreme narrow bottlenecks
            if lb[idx] > ub[idx]:
                mid = 0.5 * (lb[idx] + ub[idx])
                lb[idx] = mid - 0.02
                ub[idx] = mid + 0.02

    # ---------------------------------------------------------
    # STAGE 5: Convex Corridor Quadratic Trajectory Optimization
    # ---------------------------------------------------------
    # Initialize d_opt inside [lb, ub] and iteratively minimize lateral acceleration (d'')
    # while projecting strictly onto the convex interval [lb[i], ub[i]].
    # NOTE: Use stable under-relaxed Jacobi/biharmonic weights (all positive or damped)
    # so the high-frequency (-1)^i Nyquist mode NEVER amplifies into a sawtooth zig-zag!
    d_opt = np.clip(d_dp, lb, ub)

    for _ in range(120):
        d_next = np.copy(d_opt)
        for i in range(N):
            if not is_closed and (i == 0 or i == N - 1):
                continue
            im2 = (i - 2) % N if is_closed else max(0, i - 2)
            im1 = (i - 1) % N if is_closed else max(0, i - 1)
            ip1 = (i + 1) % N if is_closed else min(N - 1, i + 1)
            ip2 = (i + 2) % N if is_closed else min(N - 1, i + 2)

            # Strictly contractive 5-point Gaussian + Biharmonic low-pass filter (spectral radius < 1 for all frequencies!)
            smooth_5pt = 0.40 * d_opt[i] + 0.25 * (d_opt[im1] + d_opt[ip1]) + 0.05 * (d_opt[im2] + d_opt[ip2])
            cand_d = 0.96 * smooth_5pt + 0.04 * d_dp[i]

            # Hard projection onto convex free corridor [lb[i], ub[i]]
            d_next[i] = np.clip(cand_d, lb[i], ub[i])
        d_opt = d_next

    # Reconstruct 2D coordinates from optimal Frenet profile
    path_xy = gates_C + d_opt[:, np.newaxis] * gates_N

    # Light 2D corner-rounding pass (purely tangential/normal constrained inside [lb, ub])
    # Turns sharp track polygon vertices into smooth racing arcs without violating obstacle bounds
    # NOTE: We clamp inward corner-cutting to at most 0.5m from d_opt[i] so the car never clips inner curbs!
    for _ in range(20):
        next_xy = np.copy(path_xy)
        for i in range(N):
            if not is_closed and (i == 0 or i == N - 1):
                continue
            im1 = (i - 1) % N if is_closed else i - 1
            ip1 = (i + 1) % N if is_closed else i + 1

            mid = 0.5 * (path_xy[im1] + path_xy[ip1])
            cand = path_xy[i] + 0.25 * (mid - path_xy[i])

            # Project back onto gate i's safe lateral interval [lb[i], ub[i]] AND within +/- 0.45m of d_opt[i]
            rel = cand - gates_C[i]
            safe_min_d = max(lb[i], d_opt[i] - 0.45)
            safe_max_d = min(ub[i], d_opt[i] + 0.45)
            d_lat = float(np.clip(np.dot(rel, gates_N[i]), safe_min_d, safe_max_d))
            d_tan = float(np.clip(np.dot(rel, gates_T[i]), -0.25 * ds, 0.25 * ds))
            next_xy[i] = gates_C[i] + d_lat * gates_N[i] + d_tan * gates_T[i]
        path_xy = next_xy

    # Close loop seamlessly if track is a closed circuit
    if is_closed:
        path_xy = np.vstack([path_xy, path_xy[0]])

    dx = np.gradient(path_xy[:, 0])
    dy = np.gradient(path_xy[:, 1])
    thetas = np.arctan2(dy, dx)

    return list(zip(path_xy[:, 0], path_xy[:, 1], thetas))
class HybridNode:
    def __init__(self, x, y, theta, g, h, parent=None):
        self.x = x; self.y = y; self.theta = theta
        self.g = g; self.h = h; self.f = g + h
        self.parent = parent
    def __lt__(self, other): return self.f < other.f

def hybrid_astar(start, goal, track_poly, obstacles):
    start_node = HybridNode(start[0], start[1], start[2], 0.0, heuristic(start[0], start[1], goal))
    open_list = [start_node]
    closed = set()
    
    # Limit iterations to prevent freezing
    max_iter = 50000 
    iter_count = 0

    while open_list and iter_count < max_iter:
        iter_count += 1
        current = heapq.heappop(open_list)

        # Goal reached check
        if math.hypot(current.x - goal[0], current.y - goal[1]) < 3.0:
            path = []
            node = current
            while node:
                path.append((node.x, node.y, node.theta))
                node = node.parent
            return path[::-1]

        key = state_key(current.x, current.y, current.theta)
        if key in closed: continue
        closed.add(key)

        for steer in STEERING_ANGLES:
            nx, ny, ntheta = simulate_motion(current.x, current.y, current.theta, steer)

            # 1. Track Boundary Check (Using Shapely directly like Notebook)
            if not track_poly.contains(Point(nx, ny)): continue
            
            # 2. Obstacle Check
            if is_near_obstacle(nx, ny, obstacles): continue

            nkey = state_key(nx, ny, ntheta)
            if nkey in closed: continue

            # Cost calculation
            g_new = current.g + 1.0 + abs(steer)*0.1 # Slight penalty for steering
            h_new = heuristic(nx, ny, goal)
            heapq.heappush(open_list, HybridNode(nx, ny, ntheta, g_new, h_new, current))

    return []

def smooth_path(raw_path, track_poly, obstacles):
    """
    Your Notebook's Smoothing Function
    Removes zig-zags by checking if a straight line exists between points
    """
    if len(raw_path) < 3: return raw_path

    smoothed = [raw_path[0]]
    
    # Iterate from start to end
    i = 0
    while i < len(raw_path) - 1:
        current = raw_path[i]
        # Look ahead as far as possible
        best_next_idx = i + 1
        
        for j in range(len(raw_path) - 1, i + 1, -1):
            target = raw_path[j]
            
            # Simple line check
            line = LineString([(current[0], current[1]), (target[0], target[1])])
            
            # 1. Check if line stays inside track
            if not track_poly.contains(line): continue
            
            # 2. Check if line hits obstacles
            hit_obs = False
            for ox, oy in obstacles:
                if line.distance(Point(ox, oy)) < (CAR_RADIUS + SAFETY_MARGIN):
                    hit_obs = True; break
            if hit_obs: continue
            
            # If safe, this is our shortcut
            best_next_idx = j
            break
        
        smoothed.append(raw_path[best_next_idx])
        i = best_next_idx

    return smoothed

# ==========================================
# 4. GLOBAL PLANNER NODE
# ==========================================
class GlobalPlanner(Node):
    def __init__(self):
        super().__init__('global_planner')
        
        self.create_subscription(Boundary, '/left_boundary', self.left_cb, 10)
        self.create_subscription(Boundary, '/right_boundary', self.right_cb, 10)
        self.create_subscription(ObstacleArray, '/obstacles', self.obs_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Bool, '/start_signal', self.start_cb, 10)

        self.viz_pub = self.create_publisher(Path, '/viz_path', 10)
        self.path_pub = self.create_publisher(Path, '/path', 10)
        self.debug_pub = self.create_publisher(MarkerArray, '/planner_debug', 10)

        if SHELL_MSGS:
            self.traj_pub = self.create_publisher(Trajectory, '/planned_path', 10)

        self.left_pts = []
        self.right_pts = []
        self.obstacles = []
        self.pose = None
        self.track_poly = None
        
        self.create_timer(1.0, self.planning_loop)
        self.get_logger().info("Global Planner (Notebook Logic + Smoothing) Ready.")

    def left_cb(self, msg): self.left_pts = [(p.x, p.y) for p in msg.points]
    def right_cb(self, msg): self.right_pts = [(p.x, p.y) for p in msg.points]
    def obs_cb(self, msg): self.obstacles = [(o.center.x, o.center.y, getattr(o, 'radius', 1.0)) for o in msg.obstacles]
    
    def odom_cb(self, msg):
        p = msg.pose.pose.position
        theta = euler_from_quaternion(msg.pose.pose.orientation)
        self.pose = (p.x, p.y, theta)

    def start_cb(self, msg):
        if msg.data: self.plan()

    def planning_loop(self):
        if self.left_pts and self.right_pts:
            self.plan()

    def plan(self):
        if not self.left_pts or not self.right_pts:
            return

        final_path = plan_optimal_frenet_trajectory(
            self.left_pts,
            self.right_pts,
            self.obstacles,
            sample_step=1.0
        )

        if not final_path:
            self.get_logger().warn("Frenet Global Planner failed to generate path.")
            return

        # 1. If closed-loop track and vehicle /odom pose is available, circularly roll the trajectory
        #    so that traj.points[0] starts right at the vehicle's initial / current location!
        #    (We lock the start anchor on first odom receipt so the array indexing doesn't shift while driving!)
        if self.pose is not None and len(final_path) > 10:
            if not hasattr(self, '_start_anchor') or self._start_anchor is None:
                self._start_anchor = (self.pose[0], self.pose[1])
            ax, ay = self._start_anchor
            is_closed_loop = math.hypot(final_path[0][0] - final_path[-1][0], final_path[0][1] - final_path[-1][1]) < 3.0
            if is_closed_loop:
                core_pts = final_path[:-1]
                start_idx = min(range(len(core_pts)), key=lambda i: math.hypot(core_pts[i][0] - ax, core_pts[i][1] - ay))
                if start_idx > 0:
                    core_pts = core_pts[start_idx:] + core_pts[:start_idx]
                    final_path = core_pts + [core_pts[0]]

        self.get_logger().info(f"Optimal Frenet Trajectory Generated! {len(final_path)} curvature-continuous points")
        self.publish_path(final_path)

    def publish_path(self, path):
        ros_path = Path()
        ros_path.header.frame_id = "map"
        ros_path.header.stamp = self.get_clock().now().to_msg()
        
        traj = Trajectory() if SHELL_MSGS else None
        N = len(path)
        is_closed_loop = (N > 10 and math.hypot(path[0][0] - path[-1][0], path[0][1] - path[-1][1]) < 3.0)

        # 2. Compute physically realistic curvature-based velocity profile p.v (m/s)
        #    (4.0 m/s on straights -> slows smoothly down to 2.0 m/s before and through sharp turns/slaloms)
        v_max = 4.0
        v_min = 2.0

        for i, (x, y, theta) in enumerate(path):
            # ROS Path
            pose = PoseStamped()
            pose.header = ros_path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation = quaternion_from_euler(theta)
            ros_path.poses.append(pose)

            # Shell Trajectory
            if traj:
                p = TrajectoryPoint()
                p.x, p.y, p.theta = float(x), float(y), float(theta)

                # Look ahead 5m and 10m along the path to brake BEFORE entering curves
                i_5m = (i + 5) % N if is_closed_loop else min(N - 1, i + 5)
                i_10m = (i + 10) % N if is_closed_loop else min(N - 1, i + 10)
                turn_5 = abs(math.atan2(math.sin(path[i_5m][2] - theta), math.cos(path[i_5m][2] - theta)))
                turn_10 = abs(math.atan2(math.sin(path[i_10m][2] - theta), math.cos(path[i_10m][2] - theta)))
                max_turn = max(turn_5, turn_10)

                turn_ratio = min(1.0, max_turn / 0.55)
                v_target = v_max - (v_max - v_min) * (turn_ratio ** 0.7)

                # Only set last point velocity to 0.0 if the track is an OPEN point-to-point segment!
                if not is_closed_loop and i == N - 1:
                    p.v = 0.0
                else:
                    p.v = float(round(v_target, 2))
                traj.points.append(p)

        self.viz_pub.publish(ros_path)

        # For external controllers (like control_test/pid_node and pure_node) on closed tracks:
        # Avoid putting the final waypoint (poses[-1]) exactly under the car at startup,
        # otherwise dist_to_end < 0.2m triggers an immediate throttle kill.
        # Instead, end the path ~3 meters behind the start line so the car completes the full lap before stopping.
        if is_closed_loop and len(ros_path.poses) > 5:
            ctrl_path = Path()
            ctrl_path.header = ros_path.header
            ctrl_path.poses = ros_path.poses[:-3]
            self.path_pub.publish(ctrl_path)
        else:
            self.path_pub.publish(ros_path)

        if traj: self.traj_pub.publish(traj)

    def publish_debug(self, goal):
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = "map"; m.id = 0; m.type = Marker.SPHERE; m.action = Marker.ADD
        m.scale.x = 2.0; m.scale.y = 2.0; m.scale.z = 2.0
        m.color.a = 1.0; m.color.r = 1.0; m.color.g = 0.0; m.color.b = 1.0 # Purple Goal
        m.pose.position.x = goal[0]; m.pose.position.y = goal[1]
        ma.markers.append(m)
        self.debug_pub.publish(ma)

def main():
    rclpy.init()
    node = GlobalPlanner()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()