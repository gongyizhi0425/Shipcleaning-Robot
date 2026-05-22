#!/usr/bin/env python3
"""
python3 src/scripts/sim_physics_optimizer.py

Robust ROS 2 + Gazebo Fortress parameter optimizer for matching simulated
/uwb_pose data to real rosbag data. No plotting, no rosbag recording.
Direct topic subscription and in-memory evaluation.



"""

import os
import sys
import signal
import subprocess
import time
import threading
import argparse
import logging
from pathlib import Path
from typing import Dict, List, Tuple, Optional, Any
from dataclasses import dataclass, asdict
import csv
import json

import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')  # Non-interactive backend
import matplotlib.pyplot as plt
from scipy.optimize import differential_evolution, OptimizeResult
from scipy.stats import norm
from scipy.spatial.distance import cdist

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
import rosbag2_py
from rclpy.serialization import deserialize_message


# ============================================================================
# CONFIGURATION
# ============================================================================

# Configuration class to avoid global declaration issues
class Config:
    # Input/Output Configuration
    PATH_BASE_YAML = "/root/ros2_ws/src/simulations/gazebo_launch/config/sim_params.yaml"
    OUTPUT_DIR = "/root/ros2_ws/optimization_results/physics_optimizer"
    LAUNCH_CMD = "ros2 launch gazebo_launch start_gazebo.launch.py headless:=true"
    REAL_BAG_PATH = "/root/ros2_ws/rosbags/unit_square_test_2_smoothed"
    CMDVEL_BAG_PATH = "/root/ros2_ws/rosbags/unit_square_test_2_smoothed"
    
    # Topic Configuration
    TOPIC_UWB_REAL = "/uwb_pose_smoothed"  # Real measured data from rosbag
    TOPIC_UWB_SIM = "/uwb_pose"  # Simulated data from Gazebo
    TOPIC_IMU_REAL = "/imu_corrected"  # Real IMU data from rosbag
    TOPIC_IMU_SIM = "/imu_corrected"  # Simulated IMU data
    TOPIC_ODOM_REAL = "/odom_rough"  # Real odometry from rosbag
    TOPIC_ODOM_SIM = "/odom_rough"  # Simulated odometry
    TOPIC_CMDVEL = "/controller/cmd_vel"
    MSG_UWB_TYPE = "geometry_msgs/msg/PoseWithCovarianceStamped"
    MSG_IMU_TYPE = "sensor_msgs/msg/Imu"
    MSG_ODOM_TYPE = "nav_msgs/msg/Odometry"
    
    # Optimization Parameters
    MAX_EVALS = 1000  # Maximum evaluations for Bayesian Optimization (~8-12h runtime)
    TARGET_COST = 0.05  # Target RMSE in meters (5cm realistic goal)
    PATIENCE = 1000  # Stop if no improvement for N evaluations
    TIMEOUT_SIM_START = 40  # Seconds to wait for simulation to start
    TIMEOUT_PLAYBACK = 120  # Seconds for bag playback
    TIMEOUT_TOTAL_PER_TRIAL = 180  # Total timeout per trial
    DT_RESAMPLE = 0.02  # 50 Hz resampling
    MOVING_AVG_WINDOW = 10  # Moving average window size for all data
    
    # Differential Evolution Parameters (better global optimization than Bayesian)
    DE_STRATEGY = 'best1bin'  # DE strategy: 'best1bin', 'rand1bin', 'best2bin', etc.
    DE_POPSIZE = 15  # Population size multiplier (total population = popsize * n_params)
    DE_MUTATION = (0.5, 1.5)  # Mutation constant range for exploration/exploitation
    DE_RECOMBINATION = 0.7  # Crossover probability
    DE_POLISH = True  # Use L-BFGS-B for final local refinement

# Parameter Search Space
# Format: name -> {min, max, scale}
# scale: "linear" or "log"
# Supports nested keys with dot notation: "physics.mu1"
# Generated from optimized sim_params.yaml with ±10% ranges
PARAM_SPACE = {
    # Physics contact parameters
    "physics.mu1": {"min": 0.2, "max": 0.8, "scale": "linear"},  # Base: 1.2112 ±10%
    "physics.mu2": {"min": 0.2, "max": 0.8, "scale": "linear"},  # Base: 1.2377 ±10%
    "physics.spinning_friction": {"min": 0.01, "max": 0.1, "scale": "linear"},  # Base: 1.6664 ±10%
    "physics.rolling_friction": {"min": 0.01, "max": 0.1, "scale": "linear"},  # Base: 1.0579 ±10%
    "physics.kp": {"min": 3839487.32, "max": 4692706.72, "scale": "log"},  # Base: 4266097 ±10%
    "physics.kd": {"min": 566.45, "max": 692.33, "scale": "linear"},  # Base: 629.39 ±10%
    "physics.wheel_x_pos": {"min": -0.00463, "max": 0.00463, "scale": "linear"},  # Base: 0.00421 ±10%
    "physics.ball_mass": {"min": 0.0000009, "max": 0.0000011, "scale": "linear"},  # Base: 0.000001 ±10%
    # Slip parameters
    "physics.slip1": {"min": 0.001237, "max": 0.001512, "scale": "linear"},  # Base: 0.01374 ±10%
    "physics.slip2": {"min": 0.001172, "max": 0.001432, "scale": "linear"},  # Base: 0.01302 ±10%
    
    # Soft contact parameters
    "physics.soft_cfm": {"min": 0.000177, "max": 0.00216, "scale": "linear"},  # Base: 0.001965 ±10%
    "physics.soft_erp": {"min": 0.42321, "max": 0.81725, "scale": "linear"},  # Base: 0.4702 ±10%

    
}


# ============================================================================
# DATA STRUCTURES
# ============================================================================

@dataclass
class TrialResult:
    """Result of a single optimization trial."""
    iteration: int
    cost: float
    failed: bool
    runtime_s: float
    params: Dict[str, float]
    acquisition_value: float = 0.0  # For Bayesian Optimization tracking


@dataclass
class PoseData:
    """Container for pose trajectory data."""
    timestamps: np.ndarray  # Seconds since start
    x: np.ndarray
    y: np.ndarray
    yaw: Optional[np.ndarray] = None  # Optional yaw angles
    imu_angular_z: Optional[np.ndarray] = None  # IMU angular velocity z
    odom_vx: Optional[np.ndarray] = None  # Odometry linear velocity x
    odom_vy: Optional[np.ndarray] = None  # Odometry linear velocity y


# ============================================================================
# LOGGING SETUP
# ============================================================================

logging.basicConfig(
    level=logging.INFO,
    format='[%(levelname)s] %(message)s'
)
logger = logging.getLogger(__name__)


# ============================================================================
# YAML UTILITIES
# ============================================================================

def load_yaml(filepath: str) -> Dict:
    """Load YAML file."""
    with open(filepath, 'r') as f:
        return yaml.safe_load(f)


def save_yaml(data: Dict, filepath: str):
    """Save YAML file."""
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    with open(filepath, 'w') as f:
        yaml.dump(data, f, default_flow_style=False, sort_keys=False)


def set_nested_value(data: Dict, key_path: str, value: Any):
    """Set nested dictionary value using dot notation.
    
    Supports array indices: "physics.wheel_inertia.0" 
    Example: set_nested_value(data, "physics.mu1", 2.5)
    """
    keys = key_path.split('.')
    current = data
    for key in keys[:-1]:
        # Check if key is an integer index (for arrays)
        if key.isdigit():
            key = int(key)
        else:
            if key not in current:
                current[key] = {}
        current = current[key]
    
    # Handle last key (could be array index)
    last_key = keys[-1]
    if last_key.isdigit():
        current[int(last_key)] = value
    else:
        current[last_key] = value


def get_nested_value(data: Dict, key_path: str, default=None) -> Any:
    """Get nested dictionary value using dot notation.
    
    Supports array indices: "physics.wheel_inertia.0"
    """
    keys = key_path.split('.')
    current = data
    for key in keys:
        # Check if key is an integer index (for arrays)
        if key.isdigit():
            key = int(key)
            if not isinstance(current, list) or key >= len(current):
                return default
        else:
            if not isinstance(current, dict) or key not in current:
                return default
        current = current[key]
    return current


def write_candidate_yaml(base_yaml_path: str, params: Dict[str, float], 
                         output_path: str):
    """Write candidate parameter YAML by updating base YAML.
    
    Writes to both the iteration-specific output_path AND directly to base_yaml_path
    so that the simulation uses the correct parameters.
    """
    base_data = load_yaml(base_yaml_path)
    
    # Update parameters
    for key, value in params.items():
        set_nested_value(base_data, key, value)
    
    # Validate inertia tensors after all parameters are set
    wheel_inertia = base_data.get('physics', {}).get('wheel_inertia', [0.00012, 0.00012, 0.00017])
    ball_inertia = base_data.get('physics', {}).get('ball_inertia', [0.00001, 0.00001, 0.00001])
    
    wheel_valid = validate_inertia(wheel_inertia[0], wheel_inertia[1], wheel_inertia[2])
    ball_valid = validate_inertia(ball_inertia[0], ball_inertia[1], ball_inertia[2])
    
    if not wheel_valid:
        logger.error(f"Invalid wheel inertia: {wheel_inertia}")
        raise ValueError(f"Wheel inertia violates triangle inequality: {wheel_inertia}")
    
    if not ball_valid:
        logger.error(f"Invalid ball inertia: {ball_inertia}")
        raise ValueError(f"Ball inertia violates triangle inequality: {ball_inertia}")
    
    # Save to iteration-specific path (for record keeping)
    save_yaml(base_data, output_path)
    logger.debug(f"Wrote candidate YAML to {output_path}")
    
    # ALSO write directly to base YAML so simulation uses these parameters
    save_yaml(base_data, base_yaml_path)
    logger.info(f"✅ Updated base YAML at {base_yaml_path} with new parameters")


# ============================================================================
# PARAMETER SAMPLING
# ============================================================================

def validate_inertia(ixx: float, iyy: float, izz: float) -> bool:
    """Validate inertia tensor (triangle inequality).
    
    For a valid inertia tensor, must satisfy:
    - Ixx + Iyy >= Izz
    - Ixx + Izz >= Iyy  
    - Iyy + Izz >= Ixx
    """
    if ixx <= 0 or iyy <= 0 or izz <= 0:
        return False
    return (ixx + iyy >= izz) and (ixx + izz >= iyy) and (iyy + izz >= ixx)


def sample_params(param_space: Dict[str, Dict], rng: np.random.Generator, max_attempts: int = 100) -> Dict[str, float]:
    """Sample parameters from the search space with validation.
    
    Args:
        param_space: Parameter space definition
        rng: Random number generator
        max_attempts: Maximum attempts to sample valid parameters
        
    Returns:
        Valid parameter dictionary
    """
    for attempt in range(max_attempts):
        params = {}
        for name, spec in param_space.items():
            min_val = spec["min"]
            max_val = spec["max"]
            scale = spec.get("scale", "linear")
            
            if scale == "log":
                # Log-uniform sampling
                log_min = np.log10(min_val)
                log_max = np.log10(max_val)
                value = 10 ** rng.uniform(log_min, log_max)
            else:
                # Linear uniform sampling
                value = rng.uniform(min_val, max_val)
            
            params[name] = float(value)
        
        # Validate inertia tensors
        wheel_valid = validate_inertia(
            params.get("physics.wheel_inertia.0", 0.00012),
            params.get("physics.wheel_inertia.1", 0.00012),
            params.get("physics.wheel_inertia.2", 0.00017)
        )
        ball_valid = validate_inertia(
            params.get("physics.ball_inertia.0", 0.00001),
            params.get("physics.ball_inertia.1", 0.00001),
            params.get("physics.ball_inertia.2", 0.00001)
        )
        
        if wheel_valid and ball_valid:
            if attempt > 0:
                logger.debug(f"Found valid parameters after {attempt + 1} attempts")
            return params
        
        if attempt % 20 == 19:
            logger.warning(f"Attempt {attempt + 1}/{max_attempts}: Invalid inertia values, resampling...")
    
    logger.error(f"Failed to sample valid parameters after {max_attempts} attempts!")
    raise ValueError("Could not sample valid inertia parameters")


# ============================================================================
# DIFFERENTIAL EVOLUTION UTILITIES
# ============================================================================

def get_de_bounds(param_space: Dict[str, Dict], param_names: List[str]) -> List[Tuple[float, float]]:
    """Get bounds for Differential Evolution.
    
    Returns bounds in original parameter space (handles log-scale internally).
    """
    bounds = []
    for name in param_names:
        spec = param_space[name]
        min_val = spec["min"]
        max_val = spec["max"]
        scale = spec.get("scale", "linear")
        
        if scale == "log":
            # Use log bounds for log-scale parameters
            bounds.append((np.log10(min_val), np.log10(max_val)))
        else:
            bounds.append((min_val, max_val))
    
    return bounds


def decode_de_params(x: np.ndarray, param_space: Dict[str, Dict], param_names: List[str]) -> Dict[str, float]:
    """Decode Differential Evolution parameters to actual parameter values.
    
    Handles log-scale parameters by converting from log10 space.
    """
    params = {}
    for i, name in enumerate(param_names):
        spec = param_space[name]
        scale = spec.get("scale", "linear")
        
        if scale == "log":
            # Convert from log10 space
            params[name] = float(10 ** x[i])
        else:
            params[name] = float(x[i])
    
    return params


# ============================================================================
# PROCESS MANAGEMENT
# ============================================================================

def start_process_in_group(cmd: List[str], cwd: str = None) -> subprocess.Popen:
    """Start process in its own process group for clean termination."""
    return subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        cwd=cwd,
        preexec_fn=os.setsid,
        env=os.environ.copy()
    )


def stop_process_group(proc: subprocess.Popen, timeout: float = 5.0):
    """Stop process group with escalating signals."""
    if proc.poll() is not None:
        return  # Already terminated
    
    pgid = os.getpgid(proc.pid)
    
    try:
        # SIGINT
        logger.debug(f"Sending SIGINT to process group {pgid}")
        os.killpg(pgid, signal.SIGINT)
        try:
            proc.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            pass
        
        # SIGTERM
        logger.debug(f"Sending SIGTERM to process group {pgid}")
        os.killpg(pgid, signal.SIGTERM)
        try:
            proc.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            pass
        
        # SIGKILL
        logger.debug(f"Sending SIGKILL to process group {pgid}")
        os.killpg(pgid, signal.SIGKILL)
        proc.wait(timeout=1.0)
    except ProcessLookupError:
        pass  # Process already gone
    except Exception as e:
        logger.warning(f"Error stopping process group: {e}")


def cleanup_gazebo_processes():
    """Kill any lingering Gazebo processes (NOT ROS core or bridges)."""
    try:
        # Only kill Gazebo server/client, not bridges or ROS daemon
        subprocess.run(
            ["pkill", "-f", "ign gazebo.*headless"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0
        )
        subprocess.run(
            ["pkill", "-f", "ign gazebo.*-s"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0
        )
        time.sleep(0.5)
        logger.debug("Cleaned up Gazebo processes")
    except Exception as e:
        logger.debug(f"Cleanup warning: {e}")


# ============================================================================
# ROS 2 UTILITIES
# ============================================================================

def wait_ros_ready(timeout: float = 30.0) -> bool:
    """Wait for ROS to be ready by checking if required topics are available."""
    start = time.time()
    logger.info("Waiting for ROS to be ready...")
    
    attempt = 0
    last_topic_count = 0
    gazebo_topics_seen = False
    uwb_pose_seen = False
    
    # We need /uwb_pose (simulated) to collect data (clock is optional in headless Docker)
    required_topics = [Config.TOPIC_UWB_SIM]
    
    while time.time() - start < timeout:
        attempt += 1
        try:
            result = subprocess.run(
                ["ros2", "topic", "list"],
                capture_output=True,
                text=True,
                timeout=5.0
            )
            if result.returncode == 0:
                topics = result.stdout.strip().split('\n')
                topic_count = len(topics)
                
                # Check for Gazebo-related topics as sign of progress
                if not gazebo_topics_seen and any('world' in t or 'gz' in t or 'odom' in t for t in topics):
                    gazebo_topics_seen = True
                    logger.info(f"Gazebo topics detected, waiting for {Config.TOPIC_UWB}...")
                
                # Check if UWB pose is available
                if not uwb_pose_seen and Config.TOPIC_UWB_SIM in topics:
                    uwb_pose_seen = True
                    logger.info(f"✓ {Config.TOPIC_UWB_SIM} topic available")
                
                # Log if topic count changed
                if topic_count != last_topic_count:
                    logger.info(f"Attempt {attempt}: Found {topic_count} topics")
                    if attempt <= 3:
                        # Show all topics in first attempts
                        logger.info(f"Topics: {', '.join(topics)}")
                    last_topic_count = topic_count
                
                # Check if all required topics are present
                all_present = all(topic in topics for topic in required_topics)
                if all_present:
                    logger.info(f"✓ ROS ready: All required topics available (took {time.time()-start:.1f}s)")
                    return True
                
            else:
                if attempt % 5 == 0:
                    logger.warning(f"Attempt {attempt}: ros2 topic list returned code {result.returncode}")
        except subprocess.TimeoutExpired:
            if attempt % 5 == 0:
                logger.warning(f"Attempt {attempt}: ros2 topic list timed out")
        except Exception as e:
            if attempt % 5 == 0:
                logger.warning(f"Attempt {attempt}: Error checking topics: {e}")
        
        time.sleep(1.0)
    
    logger.error(f"ROS did not become ready within {timeout}s")
    logger.error(f"Last topic count: {last_topic_count}")
    logger.error(f"Gazebo topics seen: {gazebo_topics_seen}")
    logger.error(f"UWB pose seen: {uwb_pose_seen}")
    return False


class UWBSubscriber(Node):
    """ROS 2 node to subscribe to /uwb_pose, /imu_corrected, and /odom_rough and collect data."""
    
    def __init__(self):
        super().__init__('uwb_subscriber')
        
        # Enable sim time
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        
        self.uwb_data: List[Tuple[float, float, float]] = []
        self.imu_data: List[Tuple[float, float]] = []  # (timestamp, angular_z)
        self.odom_data: List[Tuple[float, float, float]] = []  # (timestamp, vx, vy)
        self.start_time: Optional[float] = None
        self.collecting = True
        self.movement_detected = False
        self.movement_threshold = 0.05  # m/s - threshold for detecting forward movement
        
        # Use BEST_EFFORT QoS to match publisher
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # UWB subscription
        self.uwb_subscription = self.create_subscription(
            PoseWithCovarianceStamped,
            Config.TOPIC_UWB_SIM,
            self.uwb_callback,
            qos_profile
        )
        
        # IMU subscription
        self.imu_subscription = self.create_subscription(
            Imu,
            Config.TOPIC_IMU_SIM,
            self.imu_callback,
            qos_profile
        )
        
        # Odometry subscription
        self.odom_subscription = self.create_subscription(
            Odometry,
            Config.TOPIC_ODOM_SIM,
            self.odom_callback,
            qos_profile
        )
        
        logger.info("UWB, IMU, and Odom subscribers initialized")
    
    def uwb_callback(self, msg: PoseWithCovarianceStamped):
        """Callback for /uwb_pose messages."""
        if not self.collecting:
            return
        
        # Get timestamp in seconds
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        
        if self.start_time is None:
            self.start_time = timestamp
        
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        
        self.uwb_data.append((timestamp, x, y))
        
        # Log progress periodically
        if len(self.uwb_data) % 50 == 0:
            logger.debug(f"Collected {len(self.uwb_data)} UWB, {len(self.imu_data)} IMU, {len(self.odom_data)} Odom")
    
    def imu_callback(self, msg: Imu):
        """Callback for /imu_corrected messages."""
        if not self.collecting:
            return
        
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        angular_z = msg.angular_velocity.z
        
        self.imu_data.append((timestamp, angular_z))
    
    def odom_callback(self, msg: Odometry):
        """Callback for /odom_rough messages."""
        if not self.collecting:
            return
        
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        
        self.odom_data.append((timestamp, vx, vy))
    
    def stop_collecting(self):
        """Stop collecting data."""
        self.collecting = False
        logger.info(f"Stopped collecting. UWB: {len(self.uwb_data)}, IMU: {len(self.imu_data)}, Odom: {len(self.odom_data)}")
    
    def get_pose_data(self) -> Optional[PoseData]:
        """Get collected pose data as PoseData object."""
        if len(self.uwb_data) == 0 or len(self.odom_data) == 0:
            return None
        
        uwb_array = np.array(self.uwb_data)
        odom_array = np.array(self.odom_data)
        
        # Find first significant movement in odom data
        movement_idx = None
        for i, (t, vx, vy) in enumerate(self.odom_data):
            if abs(vx) > self.movement_threshold:
                movement_idx = i
                movement_time = t
                break
        
        if movement_idx is None:
            logger.warning("No significant movement detected in collected data")
            # Use first timestamp as fallback
            movement_time = odom_array[0, 0]
        else:
            logger.info(f"🚀 Movement detected at t={movement_time:.3f}s (vx={odom_array[movement_idx, 1]:.3f} m/s)")
        
        # Set reference time to 1s before movement
        ref_time = movement_time - 1.0
        logger.info(f"Setting reference time to {ref_time:.3f}s (1s before movement)")
        
        # Adjust all timestamps relative to ref_time
        uwb_array[:, 0] = uwb_array[:, 0] - ref_time
        
        # Prepare optional IMU and odom data
        imu_angular_z = None
        odom_vx = None
        odom_vy = None
        
        if len(self.imu_data) > 0:
            imu_array = np.array(self.imu_data)
            imu_array[:, 0] = imu_array[:, 0] - ref_time
            # Interpolate IMU to UWB timestamps
            imu_angular_z = np.interp(uwb_array[:, 0], imu_array[:, 0], imu_array[:, 1])
            # Align to start at 0 (subtract first value)
            if len(imu_angular_z) > 0:
                imu_angular_z = imu_angular_z - imu_angular_z[0]
        
        if len(self.odom_data) > 0:
            odom_array[:, 0] = odom_array[:, 0] - ref_time
            # Interpolate odom to UWB timestamps
            odom_vx = np.interp(uwb_array[:, 0], odom_array[:, 0], odom_array[:, 1])
            odom_vy = np.interp(uwb_array[:, 0], odom_array[:, 0], odom_array[:, 2])
        
        return PoseData(
            timestamps=uwb_array[:, 0],
            x=uwb_array[:, 1],
            y=uwb_array[:, 2],
            imu_angular_z=imu_angular_z,
            odom_vx=odom_vx,
            odom_vy=odom_vy
        )


def collect_sim_uwb(duration: float, timeout: float) -> Optional[PoseData]:
    """Collect simulated multi-sensor data using ROS 2 subscribers.
    
    Collects UWB pose, IMU angular velocity, and odometry data from simulation.
    
    Args:
        duration: Expected duration of data collection
        timeout: Maximum time to wait
        
    Returns:
        PoseData object with UWB, IMU, and odometry data, or None if failed
    """
    try:
        # Check if /uwb_pose (simulated) topic exists
        result = subprocess.run(
            ["ros2", "topic", "list"],
            capture_output=True,
            text=True,
            timeout=5.0
        )
        
        if Config.TOPIC_UWB_SIM not in result.stdout:
            logger.error(f"Topic {Config.TOPIC_UWB_SIM} not found! Available topics:")
            for topic in result.stdout.strip().split('\n')[:10]:
                logger.error(f"  {topic}")
            return None
        else:
            logger.info(f"✓ Topic {Config.TOPIC_UWB_SIM} is available")
        
        # Initialize ROS if not already done
        if not rclpy.ok():
            rclpy.init()
        
        # Create node and executor
        node = UWBSubscriber()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        
        # Spin in separate thread
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        
        # Wait for data collection
        start = time.time()
        last_count = 0
        while time.time() - start < timeout:
            current_count = len(node.uwb_data)
            
            # Log progress every 5 seconds
            elapsed = time.time() - start
            if int(elapsed) % 5 == 0 and int(elapsed) > 0:
                if current_count != last_count:
                    logger.debug(f"t={elapsed:.1f}s: {current_count} poses collected")
                    last_count = current_count
            
            if current_count > 0:
                # Data is being collected
                time.sleep(0.1)
            else:
                time.sleep(0.5)
            
            # Check if we have reasonable amount of data
            if current_count > 10 and elapsed > duration * 0.95:
                logger.info(f"Collected sufficient data ({current_count} poses)")
                break
        
        # Stop collecting
        node.stop_collecting()
        
        # Get data
        pose_data = node.get_pose_data()
        
        # Cleanup
        executor.shutdown()
        node.destroy_node()
        
        return pose_data
        
    except Exception as e:
        logger.error(f"Error collecting sim UWB data: {e}")
        return None


# ============================================================================
# ROSBAG READING
# ============================================================================

def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion to yaw angle in radians."""
    # Yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)
    return yaw


def calculate_trajectory_yaw(x_data: np.ndarray, y_data: np.ndarray, n_points: int = 60) -> float:
    """Calculate initial yaw angle from trajectory using first n_points.
    
    Args:
        x_data: X coordinates
        y_data: Y coordinates
        n_points: Number of points to use for calculation
        
    Returns:
        Yaw angle in radians
    """
    n_points = min(n_points, len(x_data))
    if n_points < 2:
        return 0.0
    
    # Use linear regression to find direction of motion
    x_subset = x_data[:n_points]
    y_subset = y_data[:n_points]
    
    # Calculate direction vector from start to end of subset
    dx = x_subset[-1] - x_subset[0]
    dy = y_subset[-1] - y_subset[0]
    
    # Calculate yaw angle (direction of motion from trajectory)
    yaw = np.arctan2(dy, dx) + 2.43
    
    return float(yaw)


def read_real_uwb_from_bag(bag_path: str) -> Optional[PoseData]:
    """Read real /uwb_pose_smoothed, /imu_corrected, and /odom_rough data from rosbag2.
    
    Synchronizes data to first significant forward movement (vx > 0.05 m/s).
    Reference time is set to 1s before movement detection.
    
    Returns:
        PoseData object with timestamps relative to (movement_time - 1s)
    """
    try:
        storage_options = rosbag2_py.StorageOptions(
            uri=bag_path,
            storage_id='sqlite3'
        )
        
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr'
        )
        
        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)
        
        # Set filter for all topics
        storage_filter = rosbag2_py.StorageFilter()
        storage_filter.topics = [Config.TOPIC_UWB_REAL, Config.TOPIC_IMU_REAL, Config.TOPIC_ODOM_REAL]
        reader.set_filter(storage_filter)
        
        uwb_data = []
        imu_data = []
        odom_data = []
        
        # First collect all data with absolute timestamps
        while reader.has_next():
            topic, raw_data, timestamp_ns = reader.read_next()
            
            if topic == Config.TOPIC_UWB_REAL:
                msg = deserialize_message(raw_data, PoseWithCovarianceStamped)
                msg_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                x = msg.pose.pose.position.x
                y = msg.pose.pose.position.y
                
                # Extract yaw from quaternion
                quat = msg.pose.pose.orientation
                yaw = quaternion_to_yaw(quat.x, quat.y, quat.z, quat.w)
                
                uwb_data.append((msg_time, x, y, yaw))
            
            elif topic == Config.TOPIC_IMU_REAL:
                msg = deserialize_message(raw_data, Imu)
                msg_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                angular_z = msg.angular_velocity.z
                
                imu_data.append((msg_time, angular_z))
            
            elif topic == Config.TOPIC_ODOM_REAL:
                msg = deserialize_message(raw_data, Odometry)
                msg_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                vx = msg.twist.twist.linear.x
                vy = msg.twist.twist.linear.y
                
                odom_data.append((msg_time, vx, vy))
        
        if len(uwb_data) == 0 or len(odom_data) == 0:
            logger.error(f"Insufficient data in {bag_path}")
            return None
        
        # Find first significant movement in odom data
        movement_threshold = 0.05  # m/s
        movement_time = None
        for t, vx, vy in odom_data:
            if abs(vx) > movement_threshold:
                movement_time = t
                logger.info(f"🚀 Movement detected in rosbag! vx={vx:.3f} m/s at t={movement_time:.3f}")
                break
        
        if movement_time is None:
            logger.warning("No significant movement detected in rosbag, using first timestamp")
            movement_time = odom_data[0][0]
        
        # Set reference time to 1s before movement
        ref_time = movement_time - 1.0
        logger.info(f"Setting reference time to {ref_time:.3f}s (1s before movement)")
        
        # Convert to arrays and adjust timestamps
        uwb_array = np.array(uwb_data)
        uwb_array[:, 0] = uwb_array[:, 0] - ref_time
        
        logger.info(f"Read {len(uwb_data)} UWB, {len(imu_data)} IMU, {len(odom_data)} Odom from bag")
        
        # Interpolate IMU and odom to UWB timestamps
        imu_angular_z = None
        odom_vx = None
        odom_vy = None
        
        if len(imu_data) > 0:
            imu_array = np.array(imu_data)
            imu_array[:, 0] = imu_array[:, 0] - ref_time
            imu_angular_z = np.interp(uwb_array[:, 0], imu_array[:, 0], imu_array[:, 1])
            # Align to start at 0 (subtract first value)
            if len(imu_angular_z) > 0:
                imu_angular_z = imu_angular_z - imu_angular_z[0]
        
        if len(odom_data) > 0:
            odom_array = np.array(odom_data)
            odom_array[:, 0] = odom_array[:, 0] - ref_time
            odom_vx = np.interp(uwb_array[:, 0], odom_array[:, 0], odom_array[:, 1])
            odom_vy = np.interp(uwb_array[:, 0], odom_array[:, 0], odom_array[:, 2])
        
        return PoseData(
            timestamps=uwb_array[:, 0],
            x=uwb_array[:, 1],
            y=uwb_array[:, 2],
            yaw=uwb_array[:, 3],
            imu_angular_z=imu_angular_z,
            odom_vx=odom_vx,
            odom_vy=odom_vy
        )
        
    except Exception as e:
        logger.error(f"Error reading real data from bag: {e}")
        return None


def get_bag_duration(bag_path: str) -> float:
    """Get duration of rosbag in seconds."""
    try:
        storage_options = rosbag2_py.StorageOptions(
            uri=bag_path,
            storage_id='sqlite3'
        )
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr'
        )
        
        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)
        
        metadata = reader.get_metadata()
        duration_ns = metadata.duration.nanoseconds
        duration_s = duration_ns * 1e-9
        
        return duration_s
        
    except Exception as e:
        logger.warning(f"Error getting bag duration: {e}")
        return 60.0  # Default fallback


# ============================================================================
# DATA PROCESSING
# ============================================================================

def moving_average(data: np.ndarray, window_size: int) -> np.ndarray:
    """Apply moving average filter to data.
    
    Args:
        data: Input data array
        window_size: Window size for moving average
        
    Returns:
        Filtered data (same length as input, uses valid convolution and pads edges)
    """
    if len(data) < window_size:
        return data
    
    # Use convolution for moving average
    kernel = np.ones(window_size) / window_size
    filtered = np.convolve(data, kernel, mode='valid')
    
    # Pad edges to maintain same length
    pad_start = (window_size - 1) // 2
    pad_end = window_size - 1 - pad_start
    
    # Pad with edge values
    filtered = np.concatenate([
        np.full(pad_start, filtered[0]),
        filtered,
        np.full(pad_end, filtered[-1])
    ])
    
    return filtered


# ============================================================================
# PLOTTING
# ============================================================================

def plot_trajectory(real_data: PoseData, sim_data: PoseData, 
                   iteration: int, cost: float, output_path: str):
    """Plot real and simulated trajectories, IMU, and odometry data.
    
    Creates a figure with:
    - Top left: XY trajectory
    - Top right: IMU angular velocity z
    - Bottom left: Odometry vx
    - Bottom right: Odometry vy
    
    Args:
        real_data: Real trajectory from rosbag
        sim_data: Simulated trajectory (can be None if failed)
        iteration: Current iteration number
        cost: RMSE cost value
        output_path: Path to save plot
    """
    try:
        fig = plt.figure(figsize=(16, 12))
        
        # ===== Subplot 1: XY Trajectory =====
        ax1 = plt.subplot(2, 2, 1)
        
        # Plot real trajectory
        ax1.plot(real_data.x, real_data.y, 'b-', linewidth=2.5, label='Real (uwb_pose_smoothed)', alpha=0.9, zorder=2)
        
        # Plot simulated trajectory if available
        if sim_data is not None and len(sim_data.x) > 0:
            ax1.plot(sim_data.x, sim_data.y, 'r-', linewidth=3.5, label=f'Simulated (uwb_pose, n={len(sim_data.x)})', alpha=0.8, zorder=3)
            logger.info(f"📊 Plotting {len(sim_data.x)} simulated points vs {len(real_data.x)} real points")
            logger.info(f"📊 Sim range: X=[{sim_data.x.min():.3f}, {sim_data.x.max():.3f}], Y=[{sim_data.y.min():.3f}, {sim_data.y.max():.3f}]")
            logger.info(f"📊 Real range: X=[{real_data.x.min():.3f}, {real_data.x.max():.3f}], Y=[{real_data.y.min():.3f}, {real_data.y.max():.3f}]")
            ax1.scatter(sim_data.x[::10], sim_data.y[::10], c='red', s=50, alpha=0.7, zorder=4, edgecolors='darkred', linewidth=1.0, marker='o')
        else:
            logger.warning("⚠️ No simulated data to plot!")
            ax1.text(0.5, 0.5, 'NO SIMULATED DATA\n(Check logs)', transform=ax1.transAxes, 
                    fontsize=14, color='red', alpha=0.7, ha='center', va='center',
                    bbox=dict(boxstyle='round', facecolor='yellow', alpha=0.3))
        
        # Mark start and end points
        ax1.plot(real_data.x[0], real_data.y[0], 'go', markersize=12, label='Start', zorder=5, markeredgecolor='darkgreen', markeredgewidth=2)
        ax1.plot(real_data.x[-1], real_data.y[-1], 'mo', markersize=12, label='End', zorder=5, markeredgecolor='darkmagenta', markeredgewidth=2)
        
        ax1.set_xlabel('X [m]', fontsize=12, fontweight='bold')
        ax1.set_ylabel('Y [m]', fontsize=12, fontweight='bold')
        ax1.set_title(f'Trajectory - Iter {iteration}, Cost: {cost:.4f}', fontsize=13, fontweight='bold')
        ax1.legend(loc='best', fontsize=9, framealpha=0.9)
        ax1.grid(True, alpha=0.4, linestyle='--')
        ax1.axis('equal')
        
        # ===== Subplot 2: IMU Angular Velocity Z (Yaw Rate) =====
        ax2 = plt.subplot(2, 2, 2)
        
        if real_data.imu_angular_z is not None and sim_data is not None and sim_data.imu_angular_z is not None:
            real_time = real_data.timestamps - real_data.timestamps[0]
            sim_time = sim_data.timestamps - sim_data.timestamps[0]
            
            # Apply moving average filter for plotting
            real_imu_filtered = moving_average(real_data.imu_angular_z, 10)
            sim_imu_filtered = moving_average(sim_data.imu_angular_z, 10)
            
            ax2.plot(real_time, real_imu_filtered, 'b-', linewidth=2, label='Real (filtered)', alpha=0.8)
            ax2.plot(sim_time, sim_imu_filtered, 'r-', linewidth=2, label='Simulated (filtered)', alpha=0.8)
            ax2.set_xlabel('Time [s]', fontsize=12, fontweight='bold')
            ax2.set_ylabel('Yaw Rate [rad/s]', fontsize=12, fontweight='bold')
            ax2.set_title('IMU Yaw Rate (filtered)', fontsize=13, fontweight='bold')
            ax2.legend(loc='best', fontsize=9)
            ax2.grid(True, alpha=0.4, linestyle='--')
        else:
            ax2.text(0.5, 0.5, 'No IMU data available', transform=ax2.transAxes, 
                    fontsize=12, ha='center', va='center', color='gray')
            ax2.set_title('IMU Angular Velocity (N/A)', fontsize=13)
        
        # ===== Subplot 3: Odometry Forward Velocity (VX) =====
        ax3 = plt.subplot(2, 2, 3)
        
        if real_data.odom_vx is not None and sim_data is not None and sim_data.odom_vx is not None:
            real_time = real_data.timestamps - real_data.timestamps[0]
            sim_time = sim_data.timestamps - sim_data.timestamps[0]
            
            # Apply correction factor to simulated data (0.96x)
            sim_vx_corrected = sim_data.odom_vx * 0.96
            
            # Apply moving average filter for plotting
            real_vx_filtered = moving_average(real_data.odom_vx, 10)
            sim_vx_filtered = moving_average(sim_vx_corrected, 10)
            
            ax3.plot(real_time, real_vx_filtered, 'b-', linewidth=2, label='Real (filtered)', alpha=0.8)
            ax3.plot(sim_time, sim_vx_filtered, 'r-', linewidth=2, label='Simulated (filtered)', alpha=0.8)
            ax3.set_xlabel('Time [s]', fontsize=12, fontweight='bold')
            ax3.set_ylabel('Forward Velocity [m/s]', fontsize=12, fontweight='bold')
            ax3.set_title('Odometry Forward Velocity (filtered)', fontsize=13, fontweight='bold')
            ax3.legend(loc='best', fontsize=9)
            ax3.grid(True, alpha=0.4, linestyle='--')
        else:
            ax3.text(0.5, 0.5, 'No odometry data available', transform=ax3.transAxes, 
                    fontsize=12, ha='center', va='center', color='gray')
            ax3.set_title('Odometry VX (N/A)', fontsize=13)
        
        # ===== Subplot 4: Odometry Lateral Velocity (VY) - Not Used for Optimization =====
        ax4 = plt.subplot(2, 2, 4)
        
        if real_data.odom_vy is not None and sim_data is not None and sim_data.odom_vy is not None:
            real_time = real_data.timestamps - real_data.timestamps[0]
            sim_time = sim_data.timestamps - sim_data.timestamps[0]
            
            # Apply moving average filter for plotting
            real_vy_filtered = moving_average(real_data.odom_vy, 10)
            sim_vy_filtered = moving_average(sim_data.odom_vy, 10)
            
            ax4.plot(real_time, real_vy_filtered, 'b-', linewidth=2, label='Real (filtered)', alpha=0.8)
            ax4.plot(sim_time, sim_vy_filtered, 'r-', linewidth=2, label='Simulated (filtered)', alpha=0.8)
            ax4.set_xlabel('Time [s]', fontsize=12, fontweight='bold')
            ax4.set_ylabel('Lateral Velocity [m/s]', fontsize=12, fontweight='bold')
            ax4.set_title('Odometry VY (not optimized, filtered)', fontsize=13, fontweight='bold')
            ax4.legend(loc='best', fontsize=9)
            ax4.grid(True, alpha=0.4, linestyle='--')
        else:
            ax4.text(0.5, 0.5, 'No odometry data available', transform=ax4.transAxes, 
                    fontsize=12, ha='center', va='center', color='gray')
            ax4.set_title('Odometry VY (N/A)', fontsize=13)
        
        # Save plot
        plt.tight_layout()
        plt.savefig(output_path, dpi=120, bbox_inches='tight')
        plt.close()
        
        logger.info(f"✅ Plot saved to: {output_path}")
        
    except Exception as e:
        logger.warning(f"❌ Failed to create plot: {e}")


# ============================================================================
# COST COMPUTATION
# ============================================================================

def resample_trajectory(timestamps: np.ndarray, x: np.ndarray, y: np.ndarray,
                       dt: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Resample trajectory to uniform time grid.
    
    Returns:
        (new_timestamps, new_x, new_y)
    """
    if len(timestamps) < 2:
        return timestamps, x, y
    
    # Create uniform time grid
    t_start = timestamps[0]
    t_end = timestamps[-1]
    new_timestamps = np.arange(t_start, t_end, dt)
    
    # Interpolate
    new_x = np.interp(new_timestamps, timestamps, x)
    new_y = np.interp(new_timestamps, timestamps, y)
    
    return new_timestamps, new_x, new_y


def compute_rmse_cost(real_data: PoseData, sim_data: PoseData, 
                      dt_resample: float = 0.02, moving_avg_window: int = 10) -> float:
    """Compute weighted cost between real and simulated trajectories.
    
    Cost components (each 25%):
    - UWB trajectory RMSE (25%)
    - UWB endpoint distance (25%)
    - IMU angular velocity z / yaw rate RMSE (25%)
    - Odometry forward velocity (vx) RMSE (25%)
    
    All data is filtered with moving average before comparison.
    Both trajectories are resampled to a common time grid and then
    compared over their overlapping time range.
    
    Args:
        real_data: Real trajectory data
        sim_data: Simulated trajectory data
        dt_resample: Resampling time step in seconds
        moving_avg_window: Window size for moving average filter
    
    Returns:
        Weighted cost, or inf if computation fails
    """
    try:
        # Find overlapping time range
        t_start = max(real_data.timestamps[0], sim_data.timestamps[0])
        t_end = min(real_data.timestamps[-1], sim_data.timestamps[-1])
        
        if t_end <= t_start:
            logger.warning("No overlapping time range between real and sim")
            return float('inf')
        
        # Resample UWB trajectories
        real_t, real_x, real_y = resample_trajectory(
            real_data.timestamps, real_data.x, real_data.y, dt_resample
        )
        sim_t, sim_x, sim_y = resample_trajectory(
            sim_data.timestamps, sim_data.x, sim_data.y, dt_resample
        )
        
        # Extract overlapping portions for UWB
        real_mask = (real_t >= t_start) & (real_t <= t_end)
        sim_mask = (sim_t >= t_start) & (sim_t <= t_end)
        
        real_x_overlap = real_x[real_mask]
        real_y_overlap = real_y[real_mask]
        sim_x_overlap = sim_x[sim_mask]
        sim_y_overlap = sim_y[sim_mask]
        
        # Make sure they have same length (take minimum)
        min_len = min(len(real_x_overlap), len(sim_x_overlap))
        if min_len < 10:
            logger.warning(f"Too few overlapping points: {min_len}")
            return float('inf')
        
        real_x_overlap = real_x_overlap[:min_len]
        real_y_overlap = real_y_overlap[:min_len]
        sim_x_overlap = sim_x_overlap[:min_len]
        sim_y_overlap = sim_y_overlap[:min_len]
        
        # Apply moving average to UWB data
        real_x_filtered = moving_average(real_x_overlap, moving_avg_window)
        real_y_filtered = moving_average(real_y_overlap, moving_avg_window)
        sim_x_filtered = moving_average(sim_x_overlap, moving_avg_window)
        sim_y_filtered = moving_average(sim_y_overlap, moving_avg_window)
        
        # 1. UWB trajectory RMSE (25%)
        dx = real_x_filtered - sim_x_filtered
        dy = real_y_filtered - sim_y_filtered
        uwb_trajectory_rmse = np.sqrt(np.mean(dx**2 + dy**2))
        
        # 2. UWB endpoint distance (25%)
        uwb_endpoint_distance = np.sqrt(
            (real_x_filtered[-1] - sim_x_filtered[-1])**2 + 
            (real_y_filtered[-1] - sim_y_filtered[-1])**2
        )
        
        # 3. IMU angular velocity z RMSE (25%)
        imu_cost = 0.0
        if real_data.imu_angular_z is not None and sim_data.imu_angular_z is not None:
            # Resample IMU data
            real_imu_resampled = np.interp(real_t[real_mask][:min_len], 
                                           real_data.timestamps, 
                                           real_data.imu_angular_z)
            sim_imu_resampled = np.interp(sim_t[sim_mask][:min_len], 
                                          sim_data.timestamps, 
                                          sim_data.imu_angular_z)
            
            # Apply moving average
            real_imu_filtered = moving_average(real_imu_resampled, moving_avg_window)
            sim_imu_filtered = moving_average(sim_imu_resampled, moving_avg_window)
            
            # Compute RMSE
            imu_diff = real_imu_filtered - sim_imu_filtered
            imu_cost = np.sqrt(np.mean(imu_diff**2))
        else:
            logger.warning("IMU data not available, using zero cost for IMU")
        
        # 4. Odometry forward velocity (vx) RMSE (25%)
        odom_cost = 0.0
        if real_data.odom_vx is not None and sim_data.odom_vx is not None:
            # Resample odom vx data (forward velocity only)
            real_odom_vx = np.interp(real_t[real_mask][:min_len], 
                                     real_data.timestamps, 
                                     real_data.odom_vx)
            sim_odom_vx = np.interp(sim_t[sim_mask][:min_len], 
                                    sim_data.timestamps, 
                                    sim_data.odom_vx)
            
            # Apply correction factor to simulated data (0.96x)
            sim_odom_vx = sim_odom_vx * 0.96
            
            # Apply moving average
            real_odom_vx_filtered = moving_average(real_odom_vx, moving_avg_window)
            sim_odom_vx_filtered = moving_average(sim_odom_vx, moving_avg_window)
            
            # Compute RMSE (only vx, forward velocity)
            dvx = real_odom_vx_filtered - sim_odom_vx_filtered
            odom_cost = np.sqrt(np.mean(dvx**2))
        else:
            logger.warning("Odom vx data not available, using zero cost for Odom")
        
        # Weighted cost (25% each)
        cost = 0.25 * uwb_trajectory_rmse + 0.25 * uwb_endpoint_distance + 0.25 * imu_cost + 0.25 * odom_cost
        
        logger.debug(f"UWB trajectory: {uwb_trajectory_rmse:.4f} m, "
                    f"UWB endpoint: {uwb_endpoint_distance:.4f} m, "
                    f"IMU: {imu_cost:.4f} rad/s, "
                    f"Odom: {odom_cost:.4f} m/s, "
                    f"Total: {cost:.4f}")
        
        return float(cost)
        
    except Exception as e:
        logger.error(f"Error computing cost: {e}")
        return float('inf')


# ============================================================================
# SIMULATION EXECUTION
# ============================================================================

def run_simulation_trial(candidate_yaml: str, bag_path: str, 
                        bag_duration: float, spawn_x: float = -0.5, 
                        spawn_y: float = 0.5, spawn_yaw: float = 0.0) -> Tuple[Optional[PoseData], bool]:
    """Run a single simulation trial.
    
    Args:
        candidate_yaml: Path to candidate parameter YAML
        bag_path: Path to cmd_vel rosbag
        bag_duration: Expected duration of bag playback
        spawn_x: Initial x position for robot spawn
        spawn_y: Initial y position for robot spawn
        spawn_yaw: Initial yaw angle for robot spawn (radians)
        
    Returns:
        (sim_pose_data, success_flag)
    """
    sim_proc = None
    playback_proc = None
    
    # Backup and replace default sim_params.yaml
    default_sim_params = Config.PATH_BASE_YAML
    backup_sim_params = default_sim_params + ".backup"
    
    try:
        # Backup original
        import shutil
        if os.path.exists(default_sim_params):
            shutil.copy2(default_sim_params, backup_sim_params)
            logger.debug(f"Backed up {default_sim_params} to {backup_sim_params}")
        
        # Copy candidate to default location
        shutil.copy2(candidate_yaml, default_sim_params)
        logger.info(f"\u2705 Copied candidate YAML to {default_sim_params}")
        
        # Verify the copy was successful
        logger.debug(f"Candidate YAML copied and ready for simulation")
        
        # Small delay to ensure file system sync
        time.sleep(0.5)
        
        # Start simulation with retry
        launch_cmd_parts = Config.LAUNCH_CMD.split()
        
        # Add spawn position and yaw arguments
        launch_cmd_parts.extend([
            f'spawn_x:={spawn_x}',
            f'spawn_y:={spawn_y}',
            f'spawn_yaw:={spawn_yaw}'
        ])
        
        logger.info("Starting simulation...")
        logger.info(f"Spawn position: x={spawn_x:.3f}, y={spawn_y:.3f}, yaw={spawn_yaw:.3f} rad ({np.degrees(spawn_yaw):.1f}°)")
        logger.debug(f"Launch command: {' '.join(launch_cmd_parts)}")
        
        # Always capture output for debugging startup issues
        sim_proc = subprocess.Popen(
            launch_cmd_parts,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
            text=True,
            bufsize=1
        )
        
        # Wait for ROS to be ready
        ros_ready = wait_ros_ready(timeout=Config.TIMEOUT_SIM_START)
        
        if not ros_ready:
            logger.error("Simulation failed to start - killing process and cleaning up")
            
            # Capture and log output from the failed process
            if sim_proc is not None and sim_proc.stdout:
                try:
                    # Read available output
                    import select
                    output_lines = []
                    while True:
                        ready, _, _ = select.select([sim_proc.stdout], [], [], 0.1)
                        if ready:
                            line = sim_proc.stdout.readline()
                            if line:
                                output_lines.append(line)
                            else:
                                break
                        else:
                            break
                    
                    if output_lines:
                        logger.error("=== Simulation output (last 50 lines) ===")
                        for line in output_lines[-50:]:
                            logger.error(line.rstrip())
                        logger.error("=== End of output ===")
                    else:
                        logger.error("No output captured from simulation process")
                except Exception as e:
                    logger.error(f"Error reading process output: {e}")
            
            if sim_proc is not None:
                stop_process_group(sim_proc, timeout=2.0)
            cleanup_gazebo_processes()
            return None, False
        
        # Additional stabilization time
        time.sleep(10.0)  # Wait at least 5 seconds before starting playback
        
        # Check which topics are available before playback
        result = subprocess.run(
            ["ros2", "topic", "list"],
            capture_output=True,
            text=True,
            timeout=5.0
        )
        logger.debug(f"Topics before playback: {len(result.stdout.strip().split())}")
        
        # Start bag playback (controller/cmd_vel remapped to cmd_vel_sim)
        # Gazebo DiffDrive plugin listens on cmd_vel_sim topic with RELIABLE QoS
        
        # Read real_time_factor from candidate YAML to sync playback speed
        try:
            cand_data = load_yaml(candidate_yaml)
            real_time_factor = get_nested_value(cand_data, 'gazebo_launch.real_time_factor', default=1.0)
            logger.info(f"Using real_time_factor={real_time_factor} for bag playback")
        except Exception as e:
            logger.warning(f"Could not read real_time_factor from YAML: {e}, using 1.0")
            real_time_factor = 1.0
        
        logger.info("Starting bag playback (controller/cmd_vel → cmd_vel_sim with reliable QoS)...")
        playback_cmd = [
            "ros2", "bag", "play", bag_path, "--clock",
            "--rate", str(real_time_factor),
            "--topics", "/controller/cmd_vel",
            "--remap", "/controller/cmd_vel:=/cmd_vel_sim"
        ]
        
        logger.debug(f"Playback command: {' '.join(playback_cmd)}")
        
        # NOW start playback FIRST
        logger.info("▶️  Starting bag playback...")
        playback_proc = subprocess.Popen(
            playback_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid
        )
        
        # Wait 1 second before starting data collection
        logger.info("⏳ Waiting 1s before starting data collection...")
        time.sleep(1.0)
        
        # Start UWB data collection (1s after playback started)
        logger.info("🎯 Starting UWB data collection...")
        collection_timeout = min(bag_duration * 1.5 + 10, Config.TIMEOUT_PLAYBACK)
        
        # Start collection in thread
        import queue
        result_queue = queue.Queue()
        
        def collect_in_thread():
            result = collect_sim_uwb(duration=bag_duration, timeout=collection_timeout)
            result_queue.put(result)
        
        collection_thread = threading.Thread(target=collect_in_thread, daemon=True)
        collection_thread.start()
        
        # Wait for collection to complete
        collection_thread.join(timeout=collection_timeout + 5)
        
        # Get result
        try:
            sim_data = result_queue.get(timeout=1.0)
        except queue.Empty:
            logger.error("Collection thread did not return data")
            sim_data = None
        
        # Wait for playback to finish
        try:
            playback_proc.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            logger.warning("Playback did not finish cleanly")
        
        success = sim_data is not None and len(sim_data.timestamps) > 10
        
        return sim_data, success
        
    except Exception as e:
        logger.error(f"Error in simulation trial: {e}")
        return None, False
        
    finally:
        # Clean up processes
        if playback_proc is not None:
            stop_process_group(playback_proc, timeout=2.0)
        
        if sim_proc is not None:
            stop_process_group(sim_proc, timeout=5.0)
        
        # No need to restore - next iteration will overwrite the YAML
        # Wait for processes to fully terminate
        time.sleep(1.0)


# ============================================================================
# RESULT TRACKING
# ============================================================================

def initialize_output_dir(output_dir: str):
    """Initialize output directory."""
    os.makedirs(output_dir, exist_ok=True)
    logger.info(f"Output directory: {output_dir}")


def append_history_csv(result: TrialResult, csv_path: str, param_names: List[str]):
    """Append trial result to history CSV."""
    file_exists = os.path.isfile(csv_path)
    
    with open(csv_path, 'a', newline='') as f:
        # Header
        fieldnames = ['iteration', 'cost', 'failed', 'runtime_s', 'acquisition_value'] + param_names
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        
        if not file_exists:
            writer.writeheader()
        
        # Row data
        row = {
            'iteration': result.iteration,
            'cost': result.cost,
            'failed': result.failed,
            'runtime_s': result.runtime_s,
            'acquisition_value': result.acquisition_value
        }
        for name in param_names:
            row[name] = result.params.get(name, '')
        
        writer.writerow(row)


def write_best_csv(result: TrialResult, csv_path: str, param_names: List[str]):
    """Write best result to CSV (single row)."""
    with open(csv_path, 'w', newline='') as f:
        fieldnames = ['iteration', 'cost', 'failed', 'runtime_s'] + param_names
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        
        row = {
            'iteration': result.iteration,
            'cost': result.cost,
            'failed': result.failed,
            'runtime_s': result.runtime_s
        }
        for name in param_names:
            row[name] = result.params.get(name, '')
        
        writer.writerow(row)


def write_json_results(results: List[TrialResult], json_path: str):
    """Write results to JSON file."""
    data = [asdict(r) for r in results]
    with open(json_path, 'w') as f:
        json.dump(data, f, indent=2)


# ============================================================================
# MAIN OPTIMIZATION LOOP
# ============================================================================

def optimize():
    """Main Differential Evolution optimization loop."""
    
    # Initial cleanup of any lingering processes
    logger.info("Performing initial cleanup...")
    cleanup_gazebo_processes()
    time.sleep(2.0)
    
    # Create timestamped subdirectory
    from datetime import datetime
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = os.path.join(Config.OUTPUT_DIR, f"run_{timestamp}")
    
    # Initialize
    initialize_output_dir(run_dir)
    param_names = list(PARAM_SPACE.keys())
    n_params = len(param_names)
    
    # Paths
    history_csv = os.path.join(run_dir, "history.csv")
    best_csv = os.path.join(run_dir, "best.csv")
    history_json = os.path.join(run_dir, "history.json")
    best_json = os.path.join(run_dir, "best.json")
    
    # Load real data once
    logger.info("Loading real UWB data from bag...")
    real_data = read_real_uwb_from_bag(Config.REAL_BAG_PATH)
    if real_data is None:
        logger.error("Failed to load real data. Exiting.")
        return
    
    logger.info(f"Real data: {len(real_data.timestamps)} points over "
                f"{real_data.timestamps[-1]:.1f} seconds")
    
    # Get initial position and yaw from real data
    spawn_x = float(real_data.x[0])
    spawn_y = float(real_data.y[0])
    spawn_yaw = calculate_trajectory_yaw(real_data.x, real_data.y, n_points=50)
    logger.info(f"Initial pose from rosbag: x={spawn_x:.3f}, y={spawn_y:.3f}, yaw={spawn_yaw:.3f} rad ({np.degrees(spawn_yaw):.1f}°)")
    
    # Get bag duration
    bag_duration = get_bag_duration(Config.CMDVEL_BAG_PATH)
    logger.info(f"CMD_VEL bag duration: {bag_duration:.1f} seconds")
    
    # Differential Evolution setup
    logger.info("="*70)
    logger.info("Starting DIFFERENTIAL EVOLUTION OPTIMIZATION")
    logger.info(f"Run directory: {run_dir}")
    logger.info(f"Parameters to optimize: {n_params}")
    logger.info(f"Population size: {Config.DE_POPSIZE} x {n_params} = {Config.DE_POPSIZE * n_params}")
    logger.info(f"Max evaluations: {Config.MAX_EVALS}")
    logger.info(f"Strategy: {Config.DE_STRATEGY}")
    logger.info(f"Mutation: {Config.DE_MUTATION}")
    logger.info(f"Recombination: {Config.DE_RECOMBINATION}")
    logger.info(f"Target cost: {Config.TARGET_COST} m")
    logger.info("="*70)
    
    # Tracking
    all_results: List[TrialResult] = []
    best_cost = float('inf')
    best_params = None
    iteration = 0
    
    # Get bounds for Differential Evolution
    bounds = get_de_bounds(PARAM_SPACE, param_names)
    logger.info(f"\nParameter bounds (log10 for log-scale params):")
    for i, name in enumerate(param_names):
        spec = PARAM_SPACE[name]
        scale = spec.get("scale", "linear")
        logger.info(f"  {name}: [{bounds[i][0]:.6f}, {bounds[i][1]:.6f}] ({scale})")
    logger.info(f"\nParameter bounds (log10 for log-scale params):")
    for i, name in enumerate(param_names):
        spec = PARAM_SPACE[name]
        scale = spec.get("scale", "linear")
        logger.info(f"  {name}: [{bounds[i][0]:.6f}, {bounds[i][1]:.6f}] ({scale})")
    
    # Define objective function for Differential Evolution
    def objective(x):
        nonlocal iteration, best_cost, best_params, all_results
        
        iteration += 1
        iter_start = time.time()
        
        logger.info(f"\n--- Iteration {iteration} (DE) ---")
        
        # Decode parameters
        params = decode_de_params(x, PARAM_SPACE, param_names)
        
        logger.info("Parameters:")
        for name, value in params.items():
            logger.info(f"  {name}: {value:.6f}")
        
        # Create candidate directory and YAML
        cand_dir = os.path.join(run_dir, f"iter_{iteration:03d}")
        os.makedirs(cand_dir, exist_ok=True)
        cand_yaml = os.path.join(cand_dir, "params.yaml")
        
        write_candidate_yaml(Config.PATH_BASE_YAML, params, cand_yaml)
        
        # Run simulation
        logger.info("Running simulation trial...")
        try:
            sim_data, success = run_simulation_trial(
                cand_yaml, Config.CMDVEL_BAG_PATH, bag_duration,
                spawn_x=spawn_x, spawn_y=spawn_y, spawn_yaw=spawn_yaw
            )
        except Exception as e:
            logger.error(f"Trial failed with exception: {e}")
            success = False
            sim_data = None
        
        # Compute cost
        if success and sim_data is not None:
            cost = compute_rmse_cost(real_data, sim_data, 
                                    dt_resample=Config.DT_RESAMPLE,
                                    moving_avg_window=Config.MOVING_AVG_WINDOW)
            failed = False
            
            logger.info(f"📍 Sim data: {len(sim_data.x)} points, X:[{sim_data.x.min():.2f},{sim_data.x.max():.2f}], Y:[{sim_data.y.min():.2f},{sim_data.y.max():.2f}]")
            logger.info(f"📍 Real data: {len(real_data.x)} points")
            
            # Plot trajectory
            plot_path = os.path.join(cand_dir, f"trajectory_iter_{iteration:03d}.png")
            plot_trajectory(real_data, sim_data, iteration, cost, plot_path)
        else:
            cost = 10.0  # Large penalty for failed trials
            failed = True
            logger.warning("Trial failed or insufficient data - assigning penalty cost")
        
        runtime = time.time() - iter_start
        
        # Update best
        if cost < best_cost:
            best_cost = cost
            best_params = params.copy()
            logger.info(f"🎉 NEW BEST! Cost: {cost:.4f} m")
            
            # Save new best
            best_result = TrialResult(
                iteration=iteration,
                cost=best_cost,
                failed=False,
                runtime_s=runtime,
                params=best_params,
                acquisition_value=0.0
            )
            write_best_csv(best_result, best_csv, param_names)
        else:
            logger.info(f"Cost: {cost:.4f} m (Best: {best_cost:.4f} m)")
        
        # Create result
        result = TrialResult(
            iteration=iteration,
            cost=cost,
            failed=failed,
            runtime_s=runtime,
            params=params,
            acquisition_value=0.0
        )
        
        all_results.append(result)
        append_history_csv(result, history_csv, param_names)
        
        logger.info(f"Runtime: {runtime:.1f} s")
        
        # Early stopping check
        if cost <= Config.TARGET_COST:
            logger.info(f"\n🎯 Target cost {Config.TARGET_COST} reached!")
            return cost  # Will be caught by maxfun limit
        
        return cost
    
    # Run Differential Evolution
    logger.info("\n🚀 Starting Differential Evolution...")
    
    result = differential_evolution(
        objective,
        bounds,
        strategy=Config.DE_STRATEGY,
        maxiter=(Config.MAX_EVALS // (Config.DE_POPSIZE * n_params)) + 1,  # Convert maxfun to maxiter
        popsize=Config.DE_POPSIZE,
        mutation=Config.DE_MUTATION,
        recombination=Config.DE_RECOMBINATION,
        seed=42,
        polish=Config.DE_POLISH,
        disp=True,
        workers=1,  # Sequential execution (simulations can't run in parallel)
        updating='immediate'  # Best strategy for expensive functions
    )
    
    # Final summary
    logger.info("\n" + "="*70)
    logger.info("DIFFERENTIAL EVOLUTION COMPLETE")
    logger.info("="*70)
    logger.info(f"Total evaluations: {len(all_results)}")
    logger.info(f"Successful evaluations: {sum(1 for r in all_results if not r.failed)}")
    logger.info(f"Best cost: {best_cost:.4f} m")
    logger.info(f"DE convergence: {result.success}")
    logger.info(f"DE message: {result.message}")
    
    if best_params is not None:
        logger.info("Best parameters:")
        for name, value in best_params.items():
            logger.info(f"  {name}: {value:.6f}")
    
    # Save JSON results
    write_json_results(all_results, history_json)
    if best_params is not None:
        best_result = TrialResult(
            iteration=0,
            cost=best_cost,
            failed=False,
            runtime_s=0.0,
            params=best_params,
            acquisition_value=0.0
        )
        write_json_results([best_result], best_json)
    
    logger.info(f"\nResults saved to: {run_dir}")
    logger.info(f"  - {history_csv}")
    logger.info(f"  - {best_csv}")
    logger.info(f"  - {history_json}")
    logger.info(f"  - {best_json}")


def main():
    """Main entry point."""
    parser = argparse.ArgumentParser(
        description="Optimize Gazebo simulation parameters using Differential Evolution"
    )
    parser.add_argument(
        '--max-evals', type=int, default=Config.MAX_EVALS,
        help=f'Maximum number of evaluations (default: {Config.MAX_EVALS})'
    )
    parser.add_argument(
        '--popsize', type=int, default=Config.DE_POPSIZE,
        help=f'DE population size multiplier (default: {Config.DE_POPSIZE})'
    )
    parser.add_argument(
        '--strategy', type=str, default=Config.DE_STRATEGY,
        choices=['best1bin', 'best1exp', 'rand1exp', 'randtobest1exp', 'currenttobest1exp', 'best2exp', 'rand2exp', 'randtobest1bin', 'currenttobest1bin', 'best2bin', 'rand2bin', 'rand1bin'],
        help=f'DE strategy (default: {Config.DE_STRATEGY})'
    )
    parser.add_argument(
        '--target-cost', type=float, default=Config.TARGET_COST,
        help=f'Target cost in meters (default: {Config.TARGET_COST})'
    )
    parser.add_argument(
        '--real-bag', type=str, default=Config.REAL_BAG_PATH,
        help='Path to real rosbag with /uwb_pose_smoothed'
    )
    parser.add_argument(
        '--cmdvel-bag', type=str, default=Config.CMDVEL_BAG_PATH,
        help='Path to rosbag with /cmd_vel'
    )
    parser.add_argument(
        '--output-dir', type=str, default=Config.OUTPUT_DIR,
        help='Output directory for results'
    )
    parser.add_argument(
        '--verbose', action='store_true',
        help='Enable verbose logging'
    )
    
    args = parser.parse_args()
    
    # Update Config class from args
    Config.MAX_EVALS = args.max_evals
    Config.DE_POPSIZE = args.popsize
    Config.DE_STRATEGY = args.strategy
    Config.TARGET_COST = args.target_cost
    Config.REAL_BAG_PATH = args.real_bag
    Config.CMDVEL_BAG_PATH = args.cmdvel_bag
    Config.OUTPUT_DIR = args.output_dir
    
    if args.verbose:
        logger.setLevel(logging.DEBUG)
    
    try:
        # Initialize ROS 2
        rclpy.init()
        
        # Run optimization
        optimize()
        
    except KeyboardInterrupt:
        logger.info("\nOptimization interrupted by user")
    except Exception as e:
        logger.error(f"Optimization failed: {e}", exc_info=True)
    finally:
        # Shutdown ROS 2
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == "__main__":
    main()
