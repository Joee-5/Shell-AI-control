import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32,Float32MultiArray
from nav_msgs.msg import Odometry
import optuna
import time
import numpy as np

class PIDTunerNode(Node):
    def __init__(self):
        super().__init__('pid_tuner_node')
        self.current_v = 0.0
        self.velocity_history = []
        self.errors = []
        self.gain_pub=self.create_publisher(Float32MultiArray,'/pid_gains',10)
        self.create_subscription(Float32,'/pid_error',self.error_cb,10)
        # Monitor the vehicle state
        self.create_subscription(Odometry, '/state', self.state_cb, 10)
        self.get_logger().info("🔍 Tuner Node Active: Waiting for Evaluation...")

    def error_cb(self,msg):
        self.errors.append(msg.data)

    def state_cb(self, msg):
        self.current_v = msg.twist.twist.linear.x
        self.velocity_history.append(self.current_v)

def objective(trial,tuner_node):
    # Recommend new parameters for the 110kg mass
    kp = trial.suggest_float("KP", 0.5, 4)
    ki = trial.suggest_float("KI", 0.0, 1)
    kd = trial.suggest_float("KD", 0.0, 0.1)
    msg= Float32MultiArray()
    msg.data=[float(kp),float(ki),float(kd)]
    tuner_node.gain_pub.publish(msg)
    start_time=time.monotonic()
    while time.monotonic() -start_time<1.0 :
        rclpy.spin_once(tuner_node, timeout_sec=0.1)

    tuner_node.errors.clear()
    # Initialize ROS2 for this trial
    #rclpy.init()
    #tuner_node = PIDTunerNode()
    
    # Evaluation Period (Simulate 10 seconds of driving)
    start_time = time.time()
    while (time.time() - start_time) < 10.0:
        rclpy.spin_once(tuner_node, timeout_sec=0.1)
    
    # Metric: Maximize average velocity, minimize RMSE
    if len(tuner_node.errors) == 0:
        rmse = float('inf')
    else:
        errors = np.array(tuner_node.errors)
        rmse = np.sqrt(np.mean(errors ** 2))
      
    
    print(f"Trial {trial.number + 1}")
    print(f"KP = {kp:.3f}, KI = {ki:.3f}, KD = {kd:.3f}")
    print(f"Number of errors = {len(tuner_node.errors)}")
    print(f"RMSE = {rmse:.4f}")
    return rmse



def main():
    rclpy.init()
    tuner_node = PIDTunerNode()
    try:
        study = optuna.create_study(direction="minimize")
        study.optimize(
            lambda trial: objective(trial, tuner_node),
            n_trials=10
        )
        print("\n========== BEST PID GAINS ==========")
        print(study.best_params)
        print(f"Best RMSE = {study.best_value:.4f}")

    finally:
        tuner_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()