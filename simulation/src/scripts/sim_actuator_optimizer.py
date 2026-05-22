#!/usr/bin/env python3
"""
sim_params_optimizer.py

Robust ROS 2 + Gazebo Fortress parameter optimizer for matching simulated
/joint_states data to real rosbag data. No plotting, no rosbag recording.
Direct topic subscription and in-memory evaluation. Only calculates the first 5s 

python3 src/scripts/sim_actuator_optimizer.py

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
from scipy.optimize import minimize
from scipy.stats import norm
from scipy.spatial.distance import cdist

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import rosbag2_py
from rclpy.serialization import deserialize_message


# ============================================================================
# CONFIGURATION
# ============================================================================

# Configuration class to avoid global declaration issues
class Config:
    # Input/Output Configuration
    PATH_BASE_YAML = "/root/ros2_ws/src/simulations/gazebo_launch/config/sim_params.yaml"
    OUTPUT_DIR = "/root/ros2_ws/optimization_results/actuator_optimizer"
    LAUNCH_CMD = "ros2 launch gazebo_launch start_gazebo.launch.py headless:=true"
    REAL_BAG_PATH = "/root/ros2_ws/rosbags/rosbag_chirp_test_2"
    CMDVEL_BAG_PATH = "/root/ros2_ws/rosbags/rosbag_chirp_test_2"
    
    # Topic Configuration
    TOPIC_odom_REAL = "/joint_states_smoothed"  # Real measured data from rosbag
    TOPIC_odom_SIM = "/joint_states_sim"  # Simulated data from Gazebo
    TOPIC_CMDVEL = "/controller/cmd_vel"
    MSG_odom_TYPE = "sensor_msgs/msg/JointState"
    
    # Optimization Parameters
    MAX_EVALS = 100  # Maximum evaluations for Bayesian Optimization (~8-12h runtime)
    TARGET_COST = 0.1  # Target RMSE in rad/s for joint velocities
    PATIENCE = 100  # Stop if no improvement for N evaluations
    TIMEOUT_SIM_START = 40  # Seconds to wait for simulation to start
    TIMEOUT_PLAYBACK = 120  # Seconds for bag playback
    TIMEOUT_TOTAL_PER_TRIAL = 180  # Total timeout per trial
    DT_RESAMPLE = 0.02  # 50 Hz resampling
    
    # Bayesian Optimization Parameters
    N_INITIAL_POINTS = 20 # Number of random initial samples (increased for better exploration)
    ACQUISITION_FUNC = 'EI'  # Acquisition function: 'EI', 'PI', or 'LCB'
    ACQUISITION_KAPPA = 1.96  # Exploration parameter for LCB
    ACQUISITION_XI = 0.2  # Exploration parameter for EI/PI (increased for better exploration)

# Parameter Search Space
# Format: name -> {min, max, scale}
# scale: "linear" or "log"
# Supports nested keys with dot notation: "physics.mu1"
# Optimized around best known values ±15%
# 
# CRITICAL CONSTRAINT for wheel_inertia:
# With fixed Ixx=Izz=0.0003125, triangle inequality requires:
# Ixx + Izz >= Iyy → 0.000625 >= Iyy
# Therefore: Iyy max = 0.000625 (not 0.004!)
PARAM_SPACE = {
    
    "physics.wheel_inertia.1": {"min": 0.0001, "max": 0.0002, "scale": "linear"},  # Triangle inequality: Ixx+Izz >= Iyy
    
    "actuators.max_effort": {"min": 0.1, "max": 0.8, "scale": "linear"},  # Reduced to prevent oscillations
    "actuators.damping_left": {"min": 0.0, "max": 1.55, "scale": "linear"},  # Increased max for damping
    "actuators.damping_right": {"min": 0.0, "max": 1.55, "scale": "linear"},  # Increased max for damping
    "actuators.friction_left": {"min": 0.0, "max": 0.004, "scale": "linear"},  # Add damping to stabilize
    "actuators.friction_right": {"min": 0.0, "max": 0.004, "scale": "linear"},  # Add damping to stabilize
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
class JointStateData:
    """Container for joint state trajectory data."""
    timestamps: np.ndarray  # Seconds since start
    velocity_left: np.ndarray  # wheel1_joint velocities
    velocity_right: np.ndarray  # wheel3_joint velocities
    position_left: Optional[np.ndarray] = None  # Optional positions
    position_right: Optional[np.ndarray] = None


@dataclass
class CmdVelData:
    """Container for cmd_vel reference data."""
    timestamps: np.ndarray  # Seconds since start
    linear_x: np.ndarray  # Linear velocity
    angular_z: np.ndarray  # Angular velocity
    velocity_left: np.ndarray  # Computed left wheel velocity
    velocity_right: np.ndarray  # Computed right wheel velocity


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
    
    Writes ONLY to the iteration-specific output_path for record keeping.
    The actual base YAML will be updated by run_simulation_trial() before starting the simulation.
    """
    base_data = load_yaml(base_yaml_path)
    
    # Always start with mu1 and mu2 = 0.01
    set_nested_value(base_data, 'physics.mu1', 0.01)
    set_nested_value(base_data, 'physics.mu2', 0.01)
    
    # Automatically set wheel_inertia.0 and .2 based on wheel_inertia.1 optimization range
    # Triangle inequality requires: Ixx + Izz >= Iyy
    if "physics.wheel_inertia.1" in PARAM_SPACE:
        max_iyy = PARAM_SPACE["physics.wheel_inertia.1"]["max"]
        # Set Ixx = Izz = (max_Iyy / 2) * 1.1 to ensure Ixx + Izz >= max_Iyy with 10% safety margin
        ixx_izz_value = (max_iyy / 2.0) * 1.1
        set_nested_value(base_data, 'physics.wheel_inertia.0', ixx_izz_value)
        set_nested_value(base_data, 'physics.wheel_inertia.2', ixx_izz_value)
        logger.debug(f"Auto-set wheel_inertia.0 and .2 to {ixx_izz_value:.6f} based on max_Iyy={max_iyy}")
    
    # Update parameters
    for key, value in params.items():
        set_nested_value(base_data, key, value)
    
    # Validate inertia tensors ONLY if all components are being optimized
    # (partial optimization can violate triangle inequality)
    wheel_inertia_keys = {"physics.wheel_inertia.0", "physics.wheel_inertia.1", "physics.wheel_inertia.2"}
    ball_inertia_keys = {"physics.ball_inertia.0", "physics.ball_inertia.1", "physics.ball_inertia.2"}
    
    wheel_fully_optimized = wheel_inertia_keys.issubset(set(params.keys()))
    ball_fully_optimized = ball_inertia_keys.issubset(set(params.keys()))
    
    if wheel_fully_optimized:
        wheel_inertia = base_data.get('physics', {}).get('wheel_inertia', [0.003, 0.005, 0.003])
        wheel_valid = validate_inertia(wheel_inertia[0], wheel_inertia[1], wheel_inertia[2])
        
        if not wheel_valid:
            logger.error(f"Invalid wheel inertia: {wheel_inertia}")
            raise ValueError(f"Wheel inertia violates triangle inequality: {wheel_inertia}")
    
    if ball_fully_optimized:
        ball_inertia = base_data.get('physics', {}).get('ball_inertia', [0.002, 0.002, 0.002])
        ball_valid = validate_inertia(ball_inertia[0], ball_inertia[1], ball_inertia[2])
        
        if not ball_valid:
            logger.error(f"Invalid ball inertia: {ball_inertia}")
            raise ValueError(f"Ball inertia violates triangle inequality: {ball_inertia}")
    
    # Save ONLY to iteration-specific path (for record keeping)
    save_yaml(base_data, output_path)
    logger.debug(f"Wrote candidate YAML to {output_path}")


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
            params.get("physics.wheel_inertia.0", 0.002),
            params.get("physics.wheel_inertia.1", 0.003),
            params.get("physics.wheel_inertia.2", 0.004)
        )
        ball_valid = validate_inertia(
            params.get("physics.ball_inertia.0", 0.002),
            params.get("physics.ball_inertia.1", 0.003),
            params.get("physics.ball_inertia.2", 0.004)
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
# BAYESIAN OPTIMIZATION UTILITIES
# ============================================================================

class GaussianProcess:
    """Simple Gaussian Process for Bayesian Optimization."""
    
    def __init__(self, length_scale=1.0, noise=1e-6):
        self.length_scale = length_scale
        self.noise = noise
        self.X_train = None
        self.y_train = None
        self.K_inv = None
    
    def kernel(self, X1, X2):
        """RBF kernel."""
        dists = cdist(X1 / self.length_scale, X2 / self.length_scale, metric='sqeuclidean')
        return np.exp(-0.5 * dists)
    
    def fit(self, X, y):
        """Fit GP to data."""
        self.X_train = np.array(X)
        self.y_train = np.array(y)
        
        K = self.kernel(self.X_train, self.X_train)
        K += self.noise * np.eye(len(X))
        
        try:
            self.K_inv = np.linalg.inv(K)
        except np.linalg.LinAlgError:
            # Add more noise if singular
            K += 1e-3 * np.eye(len(X))
            self.K_inv = np.linalg.inv(K)
    
    def predict(self, X_test):
        """Predict mean and std at test points."""
        X_test = np.array(X_test)
        if X_test.ndim == 1:
            X_test = X_test.reshape(1, -1)
        
        K_star = self.kernel(self.X_train, X_test)
        K_star_star = self.kernel(X_test, X_test)
        
        mean = K_star.T @ self.K_inv @ self.y_train
        cov = K_star_star - K_star.T @ self.K_inv @ K_star
        std = np.sqrt(np.maximum(np.diag(cov), 0))
        
        return mean, std


def expected_improvement(X, gp, y_best, xi=0.01):
    """Expected Improvement acquisition function."""
    mean, std = gp.predict(X)
    
    with np.errstate(divide='ignore'):
        imp = mean - y_best - xi
        Z = imp / std
        ei = imp * norm.cdf(Z) + std * norm.pdf(Z)
        ei[std == 0.0] = 0.0
    
    return -ei  # Negative for minimization


def sample_random_params(param_space: Dict[str, Dict], n_samples: int, rng: np.random.Generator) -> np.ndarray:
    """Sample random parameters from search space."""
    samples = []
    param_names = list(param_space.keys())
    
    for _ in range(n_samples):
        sample = []
        for name in param_names:
            spec = param_space[name]
            min_val = spec["min"]
            max_val = spec["max"]
            scale = spec.get("scale", "linear")
            
            if scale == "log":
                log_min = np.log10(min_val)
                log_max = np.log10(max_val)
                value = 10 ** rng.uniform(log_min, log_max)
            else:
                value = rng.uniform(min_val, max_val)
            
            sample.append(value)
        samples.append(sample)
    
    return np.array(samples)


def normalize_params(x: np.ndarray, param_space: Dict[str, Dict], param_names: List[str]) -> np.ndarray:
    """Normalize parameters to [0, 1]."""
    x_norm = np.zeros_like(x)
    for i, name in enumerate(param_names):
        spec = param_space[name]
        min_val = spec["min"]
        max_val = spec["max"]
        scale = spec.get("scale", "linear")
        
        if scale == "log":
            log_min = np.log10(min_val)
            log_max = np.log10(max_val)
            log_val = np.log10(x[i])
            x_norm[i] = (log_val - log_min) / (log_max - log_min)
        else:
            x_norm[i] = (x[i] - min_val) / (max_val - min_val)
    
    return x_norm


def denormalize_params(x_norm: np.ndarray, param_space: Dict[str, Dict], param_names: List[str]) -> np.ndarray:
    """Denormalize parameters from [0, 1]."""
    x = np.zeros_like(x_norm)
    for i, name in enumerate(param_names):
        spec = param_space[name]
        min_val = spec["min"]
        max_val = spec["max"]
        scale = spec.get("scale", "linear")
        
        if scale == "log":
            log_min = np.log10(min_val)
            log_max = np.log10(max_val)
            log_val = log_min + x_norm[i] * (log_max - log_min)
            x[i] = 10 ** log_val
        else:
            x[i] = min_val + x_norm[i] * (max_val - min_val)
    
    return x


def array_to_params(x: np.ndarray, param_names: List[str]) -> Dict[str, float]:
    """Convert parameter array to parameter dict."""
    return {name: float(value) for name, value in zip(param_names, x)}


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
        logger.info("🧹 Cleaning up Gazebo processes...")
        
        # Kill Gazebo server/client processes
        subprocess.run(
            ["pkill", "-9", "-f", "ign gazebo"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0
        )
        
        # Also kill gz (Gazebo Fortress uses 'gz' command)
        subprocess.run(
            ["pkill", "-9", "-f", "gz sim"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0
        )
        
        # Kill ruby processes (Gazebo uses ruby for some components)
        subprocess.run(
            ["pkill", "-9", "-f", "ruby.*gz"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0
        )
        
        # Wait for processes to fully terminate
        time.sleep(2.0)
        logger.info("✅ Gazebo cleanup complete")
    except Exception as e:
        logger.warning(f"Cleanup warning: {e}")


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
    
    # We need /joint_states (simulated) to collect data (clock is optional in headless Docker)
    required_topics = [Config.TOPIC_odom_SIM]
    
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
                    logger.info(f"Gazebo topics detected, waiting for {Config.TOPIC_odom_SIM}...")
                
                # Check if joint_states is available
                if not uwb_pose_seen and Config.TOPIC_odom_SIM in topics:
                    uwb_pose_seen = True
                    logger.info(f"✓ {Config.TOPIC_odom_SIM} topic available")
                
                # Log if topic count changed
                if topic_count != last_topic_count:
                    logger.info(f"Found {topic_count} topics")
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


class JointStateSubscriber(Node):
    """ROS 2 node to subscribe to /joint_states (simulated) and collect data."""
    
    def __init__(self):
        super().__init__('joint_state_subscriber')
        
        # Enable sim time
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        
        self.data: List[Tuple[float, float, float]] = []  # (timestamp, vel_left, vel_right)
        self.start_time: Optional[float] = None
        self.collecting = True
        self.last_collected_time: float = 0.0
        self.min_dt: float = 0.01  # Minimum time between samples (100 Hz max)
        
        # Use BEST_EFFORT QoS to match Gazebo's publisher
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        from sensor_msgs.msg import JointState
        self.subscription = self.create_subscription(
            JointState,
            Config.TOPIC_odom_SIM,
            self.joint_state_callback,
            qos_profile
        )
        
        logger.info(f"JointState subscriber initialized (BEST_EFFORT QoS) for topic: {Config.TOPIC_odom_SIM}")
    
    def joint_state_callback(self, msg):
        """Callback for /joint_states messages."""
        if not self.collecting:
            return
        
        # Use system time (wallclock) to ensure real-time data collection
        # This is independent of Gazebo's simulation speed
        timestamp = time.time()
        
        if self.start_time is None:
            self.start_time = timestamp
            logger.info(f"First joint_state message received")
            logger.info(f"Available joints: {msg.name}")
        
        # Find wheel1_joint (left) and wheel3_joint (right) indices
        try:
            idx_left = msg.name.index('wheel1_joint')
            idx_right = msg.name.index('wheel3_joint')
            
            # NOTE: Negate wheel1_joint (left) to match real data sign convention
            vel_left = -msg.velocity[idx_left] if len(msg.velocity) > idx_left else 0.0
            vel_right = msg.velocity[idx_right] if len(msg.velocity) > idx_right else 0.0
            
            rel_time = timestamp - self.start_time
            
            # Downsample: Only collect if enough time has passed since last sample
            if rel_time - self.last_collected_time >= self.min_dt:
                self.data.append((rel_time, vel_left, vel_right))
                self.last_collected_time = rel_time
            
        except (ValueError, IndexError) as e:
            # Only log once to avoid spam
            if self.start_time is not None and len(self.data) == 0:
                logger.error(f"Could not extract wheel velocities: {e}")
                logger.error(f"Available joint names: {msg.name}")
                logger.error(f"Looking for: wheel1_joint, wheel3_joint")
    
    def stop_collecting(self):
        """Stop collecting data."""
        self.collecting = False
        logger.info(f"Stopped collecting. Total points: {len(self.data)}")
    
    def get_joint_state_data(self) -> Optional[JointStateData]:
        """Get collected joint state data as JointStateData object."""
        if len(self.data) == 0:
            return None
        
        data_array = np.array(self.data)
        return JointStateData(
            timestamps=data_array[:, 0],
            velocity_left=data_array[:, 1],
            velocity_right=data_array[:, 2]
        )


def collect_sim_joint_states(duration: float, timeout: float) -> Optional[JointStateData]:
    """Collect simulated joint state data using ROS 2 subscriber.
    
    Args:
        duration: Expected duration of data collection
        timeout: Maximum time to wait
        
    Returns:
        JointStateData object or None if failed
    """
    try:
        # Check if /joint_states (simulated) topic exists
        result = subprocess.run(
            ["ros2", "topic", "list"],
            capture_output=True,
            text=True,
            timeout=5.0
        )
        
        if Config.TOPIC_odom_SIM not in result.stdout:
            logger.error(f"Topic {Config.TOPIC_odom_SIM} not found! Available topics:")
            for topic in result.stdout.strip().split('\n')[:10]:
                logger.error(f"  {topic}")
            return None
        else:
            logger.info(f"✓ Topic {Config.TOPIC_odom_SIM} is available")
        
        # Check topic info to see if it's actually publishing
        topic_info = subprocess.run(
            ["ros2", "topic", "info", Config.TOPIC_odom_SIM],
            capture_output=True,
            text=True,
            timeout=5.0
        )
        logger.info(f"Topic info:\n{topic_info.stdout}")
        
        # Initialize ROS if not already done
        try:
            if not rclpy.ok():
                logger.info("Initializing rclpy context...")
                rclpy.init()
            else:
                logger.info("rclpy context already initialized")
        except Exception as e:
            logger.warning(f"rclpy.init() issue: {e}")
        
        # Create node and executor
        logger.info("Creating JointStateSubscriber node...")
        node = JointStateSubscriber()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        
        # Spin in separate thread
        logger.info("Starting executor spin thread...")
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        
        # Give subscriber time to connect
        time.sleep(2.0)
        
        # Wait for data collection (messages will arrive once bag playback starts)
        start = time.time()
        last_count = 0
        while time.time() - start < timeout:
            current_count = len(node.data)
            
            # Log progress periodically
            elapsed = time.time() - start
            if current_count != last_count and current_count % 100 == 0:
                logger.info(f"Collected {current_count} joint states (t={elapsed:.1f}s)")
                last_count = current_count
            
            if current_count > 0:
                # Data is being collected
                time.sleep(0.1)
            else:
                time.sleep(0.5)
            
            # Check if we have reasonable amount of data
            if current_count > 10 and elapsed > duration * 0.8:
                logger.info(f"Collected sufficient data ({current_count} joint states)")
                break
        
        # Stop collecting
        node.stop_collecting()
        
        # Get data BEFORE cleanup
        joint_state_data = node.get_joint_state_data()
        
        # Robust cleanup with proper ordering
        try:
            # First, remove node from executor
            executor.remove_node(node)
            time.sleep(0.1)
            
            # Then shutdown executor
            executor.shutdown()
            time.sleep(0.1)
            
            # Finally destroy node
            node.destroy_node()
            time.sleep(0.1)
        except Exception as cleanup_error:
            logger.warning(f"Cleanup warning (non-fatal): {cleanup_error}")
        
        return joint_state_data
        
    except Exception as e:
        logger.error(f"Error collecting sim joint state data: {e}")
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
    
    # Calculate yaw angle
    yaw = np.arctan2(dy, dx) # + 3.6
    
    return float(yaw)


def read_real_joint_states_from_bag(bag_path: str) -> Optional[JointStateData]:
    """Read real /joint_states_smoothed data from rosbag2.
    
    Returns:
        JointStateData object with timestamps relative to first message
    """
    try:
        from sensor_msgs.msg import JointState
        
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
        
        # Set filter for joint_states_smoothed topic
        storage_filter = rosbag2_py.StorageFilter()
        storage_filter.topics = [Config.TOPIC_odom_REAL]
        reader.set_filter(storage_filter)
        
        data = []
        start_time = None
        
        while reader.has_next():
            topic, raw_data, timestamp_ns = reader.read_next()
            
            if topic == Config.TOPIC_odom_REAL:
                msg = deserialize_message(raw_data, JointState)
                
                # Get timestamp from storage (bag recording time) for synchronization
                msg_time = timestamp_ns * 1e-9
                
                if start_time is None:
                    start_time = msg_time
                
                # Find wheel1_joint (left) and wheel3_joint (right) indices
                try:
                    idx_left = msg.name.index('wheel1_joint')
                    idx_right = msg.name.index('wheel3_joint')
                    
                    vel_left = msg.velocity[idx_left] if len(msg.velocity) > idx_left else 0.0
                    vel_right = msg.velocity[idx_right] if len(msg.velocity) > idx_right else 0.0
                    
                    rel_time = msg_time - start_time
                    data.append((rel_time, vel_left, vel_right))
                except (ValueError, IndexError) as e:
                    logger.warning(f"Could not extract wheel velocities: {e}")
                    continue
        
        if len(data) == 0:
            logger.error(f"No {Config.TOPIC_odom_REAL} messages found in {bag_path}")
            return None
        
        data_array = np.array(data)
        logger.info(f"Read {len(data)} real joint states from bag")
        
        return JointStateData(
            timestamps=data_array[:, 0],
            velocity_left=data_array[:, 1],
            velocity_right=data_array[:, 2]
        )
        
    except Exception as e:
        logger.error(f"Error reading real joint states bag: {e}")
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


def read_cmdvel_from_bag(bag_path: str, wheel_radius: float = 0.025, 
                         wheel_separation: float = 0.15182) -> Optional[CmdVelData]:
    """Read /controller/cmd_vel data from rosbag and convert to wheel velocities.
    
    Args:
        bag_path: Path to rosbag
        wheel_radius: Wheel radius in meters (from physical_static.yaml)
        wheel_separation: Wheel separation in meters (from physical_static.yaml)
        
    Returns:
        CmdVelData object with timestamps relative to first message
    """
    try:
        from geometry_msgs.msg import Twist
        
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
        
        # Set filter for cmd_vel topic
        storage_filter = rosbag2_py.StorageFilter()
        storage_filter.topics = [Config.TOPIC_CMDVEL]
        reader.set_filter(storage_filter)
        
        data = []
        start_time = None
        
        while reader.has_next():
            topic, raw_data, timestamp_ns = reader.read_next()
            
            if topic == Config.TOPIC_CMDVEL:
                msg = deserialize_message(raw_data, Twist)
                
                # Get timestamp from message storage timestamp
                msg_time = timestamp_ns * 1e-9
                
                if start_time is None:
                    start_time = msg_time
                
                rel_time = msg_time - start_time
                linear_x = msg.linear.x
                angular_z = msg.angular.z
                
                # Convert to wheel velocities using differential drive kinematics
                # v_left = (v - omega * L/2) / r
                # v_right = (v + omega * L/2) / r
                v_left = (linear_x - angular_z * wheel_separation / 2.0) / wheel_radius
                v_right = (linear_x + angular_z * wheel_separation / 2.0) / wheel_radius
                
                data.append((rel_time, linear_x, angular_z, v_left, v_right))
        
        if len(data) == 0:
            logger.error(f"No {Config.TOPIC_CMDVEL} messages found in {bag_path}")
            return None
        
        data_array = np.array(data)
        logger.info(f"Read {len(data)} cmd_vel messages from bag")
        logger.info(f"  Converted to wheel velocities using r={wheel_radius}m, L={wheel_separation}m")
        
        return CmdVelData(
            timestamps=data_array[:, 0],
            linear_x=data_array[:, 1],
            angular_z=data_array[:, 2],
            velocity_left=data_array[:, 3],
            velocity_right=data_array[:, 4]
        )
        
    except Exception as e:
        logger.error(f"Error reading cmd_vel bag: {e}")
        return None


# ============================================================================
# PLOTTING
# ============================================================================

def plot_joint_states(real_data: JointStateData, sim_data: JointStateData, 
                     iteration: int, cost: float, output_path: str,
                     cmdvel_data: Optional[CmdVelData] = None):
    """Plot real and simulated joint state velocities as time series and save to file.
    
    Args:
        real_data: Real joint states from rosbag
        sim_data: Simulated joint states (can be None if failed)
        iteration: Current iteration number
        cost: RMSE cost value
        output_path: Path to save plot
        cmdvel_data: Optional cmd_vel reference data (not used in plot)
    """
    try:
        fig, ax = plt.subplots(1, 1, figsize=(14, 8))
        
        # Find maximum velocity magnitude in real data
        real_vel_mag = np.abs(real_data.velocity_left) + np.abs(real_data.velocity_right)
        real_peak_idx = np.argmax(real_vel_mag)
        real_peak_time = real_data.timestamps[real_peak_idx]
        
        # Find maximum velocity magnitude in sim data
        if sim_data is not None and len(sim_data.velocity_left) > 0:
            sim_vel_mag = np.abs(sim_data.velocity_left) + np.abs(sim_data.velocity_right)
            sim_peak_idx = np.argmax(sim_vel_mag)
            sim_peak_time = sim_data.timestamps[sim_peak_idx]
        else:
            sim_peak_time = 0
        
        # Adjust timestamps to align ALL data to REAL joint states max
        real_t = real_data.timestamps - real_peak_time
        sim_t = sim_data.timestamps - sim_peak_time if sim_data is not None else None
        
        logger.info(f"Max alignment: real_max={real_peak_time:.3f}s, sim_max={sim_peak_time:.3f}s")
        
        # Plot real data - both wheels
        ax.plot(real_t, real_data.velocity_left, 'b-', linewidth=2.5, 
                label='Real Left (wheel1_joint)', alpha=0.9, zorder=3)
        ax.plot(real_t, real_data.velocity_right, 'g-', linewidth=2.5, 
                label='Real Right (wheel3_joint)', alpha=0.9, zorder=3)
        
        # Plot simulated data - both wheels
        if sim_data is not None and len(sim_data.velocity_left) > 0:
            ax.plot(sim_t, sim_data.velocity_left, 'r--', linewidth=2, 
                    label=f'Sim Left (n={len(sim_data.velocity_left)})', alpha=0.8)
            ax.plot(sim_t, sim_data.velocity_right, 'm--', linewidth=2, 
                    label=f'Sim Right (n={len(sim_data.velocity_right)})', alpha=0.8)
            logger.info(f"📊 Plotting {len(sim_data.velocity_left)} simulated points vs {len(real_data.velocity_left)} real points")
        else:
            logger.warning("⚠️ No simulated data to plot!")
            ax.text(0.5, 0.5, 'NO SIMULATED DATA\n(Check logs for collection errors)', 
                    transform=ax.transAxes, fontsize=16, color='red', alpha=0.7,
                    ha='center', va='center',
                    bbox=dict(boxstyle='round', facecolor='yellow', alpha=0.3))
        
        ax.set_xlabel('Time [s]', fontsize=13, fontweight='bold')
        ax.set_ylabel('Velocity [rad/s]', fontsize=13, fontweight='bold')
        
        # Limit x-axis to first 5 seconds
        ax.set_xlim(0, 5.0)
        
        # Main title
        if sim_data is None or len(sim_data.velocity_left) == 0:
            ax.set_title(f'Iteration {iteration} - FAILED (No sim data)', 
                        fontsize=15, fontweight='bold', color='red')
        else:
            ax.set_title(f'Iteration {iteration} - Joint Velocities (first 5s) - RMSE: {cost:.4f} rad/s', 
                        fontsize=15, fontweight='bold')
        
        ax.legend(loc='best', fontsize=11, framealpha=0.9)
        ax.grid(True, alpha=0.4, linestyle='--')
        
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

def resample_velocities(timestamps: np.ndarray, vel_left: np.ndarray, vel_right: np.ndarray,
                       dt: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Resample velocities to uniform time grid.
    
    Returns:
        (new_timestamps, new_vel_left, new_vel_right)
    """
    if len(timestamps) < 2:
        return timestamps, vel_left, vel_right
    
    # Create uniform time grid
    t_start = timestamps[0]
    t_end = timestamps[-1]
    new_timestamps = np.arange(t_start, t_end, dt)
    
    # Interpolate
    new_vel_left = np.interp(new_timestamps, timestamps, vel_left)
    new_vel_right = np.interp(new_timestamps, timestamps, vel_right)
    
    return new_timestamps, new_vel_left, new_vel_right


def crop_to_window(timestamps: np.ndarray, *arrays, t0: float, t1: float):
    """Crop all arrays to the window [t0, t1) based on timestamps."""
    mask = (timestamps >= t0) & (timestamps < t1)
    cropped = [arr[mask] for arr in arrays]
    return timestamps[mask], *cropped


def compute_rmse_cost(real_data: JointStateData, sim_data: JointStateData, 
                      dt_resample: float = 0.02, window_s: float = 5.0) -> float:
    """Compute RMSE cost between real and simulated joint state velocities.
    Aligns both datasets to their respective MAXIMUM velocities and compares 5s window.
    """
    try:
        # Find MAXIMUM velocity magnitude (same as plot!)
        real_vel_mag = np.abs(real_data.velocity_left) + np.abs(real_data.velocity_right)
        sim_vel_mag = np.abs(sim_data.velocity_left) + np.abs(sim_data.velocity_right)
        real_peak_idx = np.argmax(real_vel_mag)
        sim_peak_idx = np.argmax(sim_vel_mag)
        real_peak_time = real_data.timestamps[real_peak_idx]
        sim_peak_time = sim_data.timestamps[sim_peak_idx]
        
        logger.debug(f"Cost alignment: real_max={real_peak_time:.3f}s, sim_max={sim_peak_time:.3f}s")
        
        # Shift timestamps so max is at t=0 for both
        real_t_shifted = real_data.timestamps - real_peak_time
        sim_t_shifted = sim_data.timestamps - sim_peak_time
        
        # Resample both velocity profiles to uniform grid
        real_t, real_vel_left, real_vel_right = resample_velocities(
            real_t_shifted, real_data.velocity_left, real_data.velocity_right, dt_resample
        )
        sim_t, sim_vel_left, sim_vel_right = resample_velocities(
            sim_t_shifted, sim_data.velocity_left, sim_data.velocity_right, dt_resample
        )
        
        # Crop to [0, window_s] window (5s after aligned maximum)
        real_t, real_vel_left, real_vel_right = crop_to_window(
            real_t, real_vel_left, real_vel_right, t0=0.0, t1=window_s
        )
        sim_t, sim_vel_left, sim_vel_right = crop_to_window(
            sim_t, sim_vel_left, sim_vel_right, t0=0.0, t1=window_s
        )
        
        # Make sure they have same length (take minimum)
        min_len = min(len(real_vel_left), len(sim_vel_left))
        if min_len < 10:
            logger.warning(f"Too few overlapping points in window: {min_len}")
            return float('inf')
        
        real_vel_left = real_vel_left[:min_len]
        real_vel_right = real_vel_right[:min_len]
        sim_vel_left = sim_vel_left[:min_len]
        sim_vel_right = sim_vel_right[:min_len]
        
        # Compute RMSE for left wheel
        diff_left = real_vel_left - sim_vel_left
        rmse_left = np.sqrt(np.mean(diff_left**2))
        # Compute RMSE for right wheel
        diff_right = real_vel_right - sim_vel_right
        rmse_right = np.sqrt(np.mean(diff_right**2))
        # Combined RMSE (average of left and right)
        rmse_combined = (rmse_left + rmse_right) / 2.0
        
        logger.debug(f"RMSE (0-{window_s}s after max): left={rmse_left:.4f}, right={rmse_right:.4f}, combined={rmse_combined:.4f}, n={min_len}")
        return float(rmse_combined)
        
    except Exception as e:
        logger.error(f"Error computing RMSE: {e}")
        return float('inf')


# ============================================================================
# SIMULATION EXECUTION
# ============================================================================

def run_simulation_trial(candidate_yaml: str, bag_path: str, 
                        bag_duration: float, spawn_x: float = -0.5, 
                        spawn_y: float = 0.5, spawn_yaw: float = 0.0) -> Tuple[Optional[JointStateData], bool]:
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
    
    # Update default sim_params.yaml (no backup)
    default_sim_params = Config.PATH_BASE_YAML
    
    try:
        import shutil
        
        # CRITICAL: Copy to BOTH source AND install directories
        # render_sdf() reads from install directory!
        install_sim_params = "/root/ros2_ws/install/gazebo_launch/share/gazebo_launch/config/sim_params.yaml"
        
        # Copy candidate YAML to source location
        shutil.copy2(candidate_yaml, default_sim_params)
        logger.info(f"✅ Copied candidate YAML to SOURCE: {default_sim_params}")
        
        # Copy candidate YAML to install location (where render_sdf reads from!)
        if os.path.exists(os.path.dirname(install_sim_params)):
            shutil.copy2(candidate_yaml, install_sim_params)
            logger.info(f"✅ Copied candidate YAML to INSTALL: {install_sim_params}")
        else:
            logger.warning(f"Install directory not found: {install_sim_params}")
        
        # CRITICAL: Force file system sync before render_sdf() reads the file
        logger.info("⏳ Forcing file system sync...")
        os.sync()  # Force write of everything to disk
        time.sleep(1.0)
        
        # Verify ALL parameters in the target file
        loaded_params = load_yaml(default_sim_params)
        logger.info("="*50)
        logger.info("VERIFYING PARAMETERS IN sim_params.yaml:")
        logger.info(f"  actuators.max_effort: {get_nested_value(loaded_params, 'actuators.max_effort', 'N/A')}")
        logger.info(f"  actuators.damping_left: {get_nested_value(loaded_params, 'actuators.damping_left', 'N/A')}")
        logger.info(f"  actuators.damping_right: {get_nested_value(loaded_params, 'actuators.damping_right', 'N/A')}")
        logger.info(f"  actuators.friction_left: {get_nested_value(loaded_params, 'actuators.friction_left', 'N/A')}")
        logger.info(f"  actuators.friction_right: {get_nested_value(loaded_params, 'actuators.friction_right', 'N/A')}")
        logger.info(f"  physics.wheel_inertia.1: {get_nested_value(loaded_params, 'physics.wheel_inertia.1', 'N/A')}")
        logger.info("="*50)
        
        # CRITICAL: Kill any lingering Gazebo processes to ensure fresh start
        logger.info("🔄 Ensuring clean Gazebo state before launch...")
        cleanup_gazebo_processes()
        
        # Clear Python cache for render_sdf module to force reload of YAML
        logger.info("🧹 Clearing Python cache...")
        gazebo_launch_path = "/root/ros2_ws/install/gazebo_launch/lib/python3.10/site-packages/gazebo_launch"
        pycache_path = os.path.join(gazebo_launch_path, "__pycache__")
        if os.path.exists(pycache_path):
            try:
                import shutil as shutil_clean
                shutil_clean.rmtree(pycache_path)
                logger.info("✅ Python cache cleared")
            except Exception as e:
                logger.warning(f"Could not clear Python cache: {e}")
        
        # CRITICAL: Call render_sdf as subprocess to avoid Python caching
        logger.info("🔧 Rendering SDF with new parameters (as subprocess)...")
        try:
            render_cmd = ["python3", "-c", 
                         "from gazebo_launch.render_sdf import render_sdf; exit(render_sdf())"]
            render_proc = subprocess.run(
                render_cmd,
                capture_output=True,
                text=True,
                timeout=10.0,
                cwd="/root/ros2_ws"
            )
            
            if render_proc.returncode == 0:
                logger.info(f"✅ SDF rendered successfully (subprocess)")
                logger.debug(f"Output: {render_proc.stdout}")
            else:
                logger.error(f"❌ SDF rendering failed: {render_proc.stderr}")
            
            # Verify the generated SDF contains our parameters
            sdf_path = "/root/ros2_ws/install/wowbao_description/share/wowbao_description/urdf/wowbao.sdf"
            if os.path.exists(sdf_path):
                with open(sdf_path, 'r') as f:
                    sdf_content = f.read()
                
                # Get expected parameter values
                expected_max_effort = loaded_params.get('actuators', {}).get('max_effort', 0)
                expected_damping_left = loaded_params.get('actuators', {}).get('damping_left', 0)
                expected_friction_left = loaded_params.get('actuators', {}).get('friction_left', 0)
                expected_wheel_inertia = loaded_params.get('physics', {}).get('wheel_inertia', [0, 0, 0])[1]
                
                # Check for parameters in SDF (with multiple precision formats)
                found_params = []
                missing_params = []
                
                def check_param(value: float, name: str, display_name: str) -> bool:
                    """Check if parameter value appears in SDF with various precisions."""
                    # Try multiple precision levels
                    for precision in [6, 5, 4, 3]:
                        val_str = f"{value:.{precision}f}".rstrip('0').rstrip('.')
                        if val_str in sdf_content:
                            found_params.append(f"{display_name}={value:.6f}")
                            return True
                    missing_params.append(f"{display_name}={value:.6f}")
                    return False
                
                check_param(expected_max_effort, "max_effort", "max_effort")
                check_param(expected_damping_left, "damping_left", "damping_left")
                check_param(expected_friction_left, "friction_left", "friction_left")
                check_param(expected_wheel_inertia, "wheel_inertia", "wheel_inertia.1")
                
                if found_params:
                    logger.info(f"✅ Found parameters in SDF: {', '.join(found_params)}")
                if missing_params:
                    logger.warning(f"⚠️  Could not verify in SDF: {', '.join(missing_params)}")
                    
        except Exception as e:
            logger.error(f"Failed to render SDF: {e}")
            import traceback
            logger.error(traceback.format_exc())
        
        # Additional delay to ensure everything is settled
        time.sleep(1.0)
        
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
        
        # Check if process started successfully
        time.sleep(2.0)
        if sim_proc.poll() is not None:
            logger.error(f"❌ Gazebo process died immediately! Exit code: {sim_proc.returncode}")
            # Read any output
            try:
                output = sim_proc.stdout.read()
                logger.error(f"Process output:\n{output}")
            except:
                pass
            cleanup_gazebo_processes()
            return None, False
        else:
            logger.info(f"✓ Gazebo process running (PID: {sim_proc.pid})")
        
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
        
        # Stabilization time for robot spawn
        time.sleep(5.0)
        
        # Start bag playback (controller/cmd_vel remapped to cmd_vel_sim)
        # Gazebo DiffDrive plugin listens on cmd_vel_sim topic with RELIABLE QoS
        # NOTE: --clock flag syncs playback with Gazebo's /clock automatically
        
        logger.info("Starting bag playback (controller/cmd_vel → cmd_vel_sim with reliable QoS)...")
        playback_cmd = [
            "ros2", "bag", "play", bag_path, "--clock",
            "--rate", "1.0",  # Always 1.0 - syncs via /clock topic
            "--topics", "/controller/cmd_vel",
            "--remap", "/controller/cmd_vel:=/cmd_vel_sim"
        ]
        
        logger.debug(f"Playback command: {' '.join(playback_cmd)}")
        
        # Start joint state data collection BEFORE playback starts
        # This ensures we capture from the very beginning
        logger.info("🎯 Starting joint state data collection...")
        collection_timeout = min(bag_duration * 1.5 + 10, Config.TIMEOUT_PLAYBACK)
        
        # Start collection in thread
        import queue
        result_queue = queue.Queue()
        
        def collect_in_thread():
            result = collect_sim_joint_states(duration=bag_duration, timeout=collection_timeout)
            result_queue.put(result)
        
        collection_thread = threading.Thread(target=collect_in_thread, daemon=True)
        collection_thread.start()
        
        # Small delay to ensure subscriber is ready
        time.sleep(1.0)
        
        # NOW start playback
        logger.info("▶️  Starting bag playback...")
        playback_proc = subprocess.Popen(
            playback_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid
        )
        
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
        logger.info("🛑 Stopping simulation and playback processes...")
        
        if playback_proc is not None:
            stop_process_group(playback_proc, timeout=2.0)
        
        if sim_proc is not None:
            stop_process_group(sim_proc, timeout=5.0)
        
        # CRITICAL: Aggressive cleanup to ensure next trial starts fresh
        cleanup_gazebo_processes()
        
        # No need to restore - next iteration will overwrite the YAML
        # Wait longer for complete cleanup
        logger.info("⏳ Waiting for complete process termination...")
        time.sleep(3.0)
        logger.info("✅ Trial cleanup complete")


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


def optimize_scipy():
    """Optimize using scipy.optimize.minimize (L-BFGS-B) with box bounds.

    Each objective evaluation runs a simulation trial and computes RMSE cost.
    Results are appended to CSV/JSON as in the original flow.
    """
    # Initial cleanup
    logger.info("Performing initial cleanup (scipy optimizer)...")
    cleanup_gazebo_processes()
    time.sleep(1.0)

    # Prepare run directory
    from datetime import datetime
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = os.path.join(Config.OUTPUT_DIR, f"scipy_run_{timestamp}")
    initialize_output_dir(run_dir)

    param_names = list(PARAM_SPACE.keys())
    n_params = len(param_names)

    history_csv = os.path.join(run_dir, "history.csv")
    best_csv = os.path.join(run_dir, "best.csv")
    history_json = os.path.join(run_dir, "history.json")

    # Load real data
    logger.info("Loading real joint state data from bag...")
    real_data = read_real_joint_states_from_bag(Config.REAL_BAG_PATH)
    if real_data is None:
        logger.error("Failed to load real data. Exiting.")
        return

    # Load cmd_vel reference (optional)
    cmdvel_ref = read_cmdvel_from_bag(Config.CMDVEL_BAG_PATH)

    # Get bag duration
    bag_duration = get_bag_duration(Config.CMDVEL_BAG_PATH)

    # Build bounds and initial guess (midpoint)
    bounds = []
    x0 = []
    for name in param_names:
        spec = PARAM_SPACE[name]
        lo = float(spec["min"])
        hi = float(spec["max"])
        bounds.append((lo, hi))
        x0.append((lo + hi) / 2.0)

    all_results: List[TrialResult] = []
    best_cost = float('inf')
    best_params = None
    iteration = 0

    def objective(x_array: np.ndarray) -> float:
        nonlocal iteration, best_cost, best_params
        iteration += 1
        iter_start = time.time()

        params = array_to_params(x_array, param_names)

        logger.info(f"\n--- SciPy Iteration {iteration} ---")
        logger.info("Candidate parameters:")
        for k, v in params.items():
            logger.info(f"  {k}: {v}")

        # Candidate directory
        cand_dir = os.path.join(run_dir, f"iter_{iteration:03d}")
        os.makedirs(cand_dir, exist_ok=True)
        cand_yaml = os.path.join(cand_dir, "params.yaml")

        try:
            write_candidate_yaml(Config.PATH_BASE_YAML, params, cand_yaml)
        except Exception as e:
            logger.error(f"Failed to write candidate YAML: {e}")
            cost = float('inf')
            failed = True
            runtime = time.time() - iter_start
            result = TrialResult(iteration=iteration, cost=cost, failed=failed, runtime_s=runtime, params=params)
            all_results.append(result)
            append_history_csv(result, history_csv, param_names)
            return cost

        # Run simulation trial
        try:
            sim_data, success = run_simulation_trial(cand_yaml, Config.CMDVEL_BAG_PATH, bag_duration)
        except Exception as e:
            logger.error(f"Simulation trial exception: {e}")
            sim_data = None
            success = False

        if success and sim_data is not None:
            cost = compute_rmse_cost(real_data, sim_data, dt_resample=Config.DT_RESAMPLE, window_s=5.0)
            failed = False

            # Save plot for this candidate
            plot_path = os.path.join(cand_dir, f"joint_states_iter_{iteration:03d}.png")
            try:
                plot_joint_states(real_data, sim_data, iteration, cost, plot_path, cmdvel_data=cmdvel_ref)
            except Exception as e:
                logger.warning(f"Failed to create plot for iteration {iteration}: {e}")
        else:
            cost = float('inf')
            failed = True

        runtime = time.time() - iter_start

        # Record result
        result = TrialResult(iteration=iteration, cost=cost, failed=failed, runtime_s=runtime, params=params)
        all_results.append(result)
        append_history_csv(result, history_csv, param_names)

        # Update best
        if (not failed) and cost < best_cost:
            best_cost = cost
            best_params = params.copy()
            write_best_csv(result, best_csv, param_names)
            write_json_results([result], history_json)
            logger.info(f"New best: cost={best_cost:.4f}")

        logger.info(f"Iteration runtime: {runtime:.1f}s, cost: {cost}")
        return cost

    # Run minimize
    logger.info("Starting SciPy minimize... (this will run simulation trials for each evaluation)")
    try:
        res = minimize(
            objective,
            x0=np.array(x0),
            bounds=bounds,
            method='L-BFGS-B',
            options={'maxiter': Config.MAX_EVALS}
        )
        logger.info(f"Minimize finished: success={res.success}, status={res.status}, message={res.message}")
    except Exception as e:
        logger.error(f"Minimize failed: {e}")

    # Final save
    write_json_results(all_results, history_json)
    if best_params is not None:
        best_result = TrialResult(iteration=0, cost=best_cost, failed=False, runtime_s=0.0, params=best_params)
        write_json_results([best_result], os.path.join(run_dir, 'best.json'))

    logger.info(f"SciPy optimization finished. Results in: {run_dir}")


# ============================================================================
# MAIN OPTIMIZATION LOOP
# ============================================================================

# ============================================================================
# MAIN OPTIMIZATION LOOP
# ============================================================================

def optimize():
    """Main Bayesian Optimization loop."""
    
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
    logger.info("Loading real joint state data from bag...")
    real_data = read_real_joint_states_from_bag(Config.REAL_BAG_PATH)
    if real_data is None:
        logger.error("Failed to load real data. Exiting.")
        return
    
    logger.info(f"Real data: {len(real_data.timestamps)} points over "
                f"{real_data.timestamps[-1]:.1f} seconds")
    logger.info(f"  Left wheel velocity range: [{real_data.velocity_left.min():.3f}, {real_data.velocity_left.max():.3f}] rad/s")
    logger.info(f"  Right wheel velocity range: [{real_data.velocity_right.min():.3f}, {real_data.velocity_right.max():.3f}] rad/s")
    
    # Load cmd_vel reference data
    logger.info("Loading cmd_vel reference data from bag...")
    cmdvel_ref = read_cmdvel_from_bag(Config.CMDVEL_BAG_PATH)
    if cmdvel_ref is not None:
        logger.info(f"Cmd_vel reference: {len(cmdvel_ref.timestamps)} points")
        logger.info(f"  Left wheel ref range: [{cmdvel_ref.velocity_left.min():.3f}, {cmdvel_ref.velocity_left.max():.3f}] rad/s")
        logger.info(f"  Right wheel ref range: [{cmdvel_ref.velocity_right.min():.3f}, {cmdvel_ref.velocity_right.max():.3f}] rad/s")
    else:
        logger.warning("Could not load cmd_vel reference data - plots will not show reference")
    
    # Default spawn position (can be adjusted as needed)
    spawn_x = -0.5
    spawn_y = 0.5
    spawn_yaw = 0.0
    logger.info(f"Using default spawn pose: x={spawn_x:.3f}, y={spawn_y:.3f}, yaw={spawn_yaw:.3f} rad")
    
    # Get bag duration
    bag_duration = get_bag_duration(Config.CMDVEL_BAG_PATH)
    logger.info(f"CMD_VEL bag duration: {bag_duration:.1f} seconds")
    
    # Bayesian Optimization setup
    logger.info("="*70)
    logger.info("Starting BAYESIAN OPTIMIZATION")
    logger.info(f"Run directory: {run_dir}")
    logger.info(f"Parameters to optimize: {n_params}")
    logger.info(f"Initial random samples: {Config.N_INITIAL_POINTS}")
    logger.info(f"Max evaluations: {Config.MAX_EVALS}")
    logger.info(f"Acquisition function: {Config.ACQUISITION_FUNC}")
    logger.info(f"Target cost: {Config.TARGET_COST} m")
    logger.info(f"Patience: {Config.PATIENCE} evaluations")
    logger.info("="*70)
    
    # Tracking
    all_results: List[TrialResult] = []
    best_cost = float('inf')
    best_params = None
    evaluations_since_improvement = 0
    iteration = 0
    
    # Initialize Gaussian Process
    gp = GaussianProcess(length_scale=0.3)
    rng = np.random.default_rng(42)
    
    # Storage for BO
    X_observed = []  # Normalized parameter vectors
    y_observed = []  # Costs
    
    logger.info("Bayesian Optimization initialized, starting optimization...")
    
    # Phase 1: Random initialization
    logger.info(f"\n=== Phase 1: Random Initialization ({Config.N_INITIAL_POINTS} samples) ===")
    init_samples = sample_random_params(PARAM_SPACE, Config.N_INITIAL_POINTS, rng)
    
    for x_sample in init_samples:
        iteration += 1
        iter_start = time.time()
        
        logger.info(f"\n--- Iteration {iteration}/{Config.MAX_EVALS} (Random Init) ---")
        
        params = array_to_params(x_sample, param_names)
        
        logger.info("NEW CANDIDATE PARAMETERS:")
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
            cost = compute_rmse_cost(real_data, sim_data, dt_resample=Config.DT_RESAMPLE)
            failed = False
            
            logger.info(f"📍 Sim data: {len(sim_data.velocity_left)} points")
            logger.info(f"  Left: [{sim_data.velocity_left.min():.3f}, {sim_data.velocity_left.max():.3f}] rad/s")
            logger.info(f"  Right: [{sim_data.velocity_right.min():.3f}, {sim_data.velocity_right.max():.3f}] rad/s")
            
            # Plot joint states
            plot_path = os.path.join(cand_dir, f"joint_states_iter_{iteration:03d}.png")
            plot_joint_states(real_data, sim_data, iteration, cost, plot_path, cmdvel_data=cmdvel_ref)
        else:
            cost = 10.0  # Large penalty for failed trials
            failed = True
            logger.warning("Trial failed or insufficient data - assigning penalty cost")
        
        runtime = time.time() - iter_start
        
        # Store normalized observations
        x_norm = normalize_params(x_sample, PARAM_SPACE, param_names)
        X_observed.append(x_norm)
        y_observed.append(cost)
        
        # Update best
        if cost < best_cost:
            best_cost = cost
            best_params = params.copy()
            evaluations_since_improvement = 0
            logger.info(f"🎉 NEW BEST! Cost: {cost:.4f} rad/s")
            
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
            evaluations_since_improvement += 1
            logger.info(f"Cost: {cost:.4f} rad/s (Best: {best_cost:.4f} rad/s)")
        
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
        if best_cost <= Config.TARGET_COST:
            logger.info(f"\n🎯 Target cost {Config.TARGET_COST} reached!")
            break
    
    # Phase 2: Bayesian Optimization
    logger.info(f"\n=== Phase 2: Bayesian Optimization ===")
    
    while iteration < Config.MAX_EVALS:
        # Fit GP to observations
        gp.fit(X_observed, y_observed)
        
        # Optimize acquisition function
        def acq_func(x_norm):
            x_norm_clipped = np.clip(x_norm, 0, 1)
            return expected_improvement(x_norm_clipped.reshape(1, -1), gp, best_cost, xi=Config.ACQUISITION_XI)[0]
        
        # Multi-start optimization of acquisition function
        best_acq = float('inf')
        best_x_norm = None
        
        for _ in range(10):
            x0 = rng.uniform(0, 1, n_params)
            res = minimize(acq_func, x0, method='L-BFGS-B', bounds=[(0, 1)] * n_params)
            if res.fun < best_acq:
                best_acq = res.fun
                best_x_norm = res.x
        
        if best_x_norm is None:
            logger.warning("Acquisition optimization failed, using random sample")
            best_x_norm = rng.uniform(0, 1, n_params)
        
        # Denormalize to actual parameter values
        x_next = denormalize_params(best_x_norm, PARAM_SPACE, param_names)
        
        iteration += 1
        iter_start = time.time()
        
        logger.info(f"\n--- Iteration {iteration}/{Config.MAX_EVALS} (BO) ---")
        logger.info(f"Acquisition value: {-best_acq:.4f}")
        
        params = array_to_params(x_next, param_names)
        
        logger.info("NEW CANDIDATE PARAMETERS:")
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
            cost = compute_rmse_cost(real_data, sim_data, dt_resample=Config.DT_RESAMPLE)
            failed = False
            
            logger.info(f"📍 Sim data: {len(sim_data.velocity_left)} points")
            logger.info(f"  Left: [{sim_data.velocity_left.min():.3f}, {sim_data.velocity_left.max():.3f}] rad/s")
            logger.info(f"  Right: [{sim_data.velocity_right.min():.3f}, {sim_data.velocity_right.max():.3f}] rad/s")
            
            # Plot joint states
            plot_path = os.path.join(cand_dir, f"joint_states_iter_{iteration:03d}.png")
            plot_joint_states(real_data, sim_data, iteration, cost, plot_path, cmdvel_data=cmdvel_ref)
        else:
            cost = 10.0  # Large penalty for failed trials
            failed = True
            logger.warning("Trial failed or insufficient data - assigning penalty cost")
        
        runtime = time.time() - iter_start
        
        # Store observation
        X_observed.append(best_x_norm)
        y_observed.append(cost)
        
        # Update best
        if cost < best_cost:
            best_cost = cost
            best_params = params.copy()
            evaluations_since_improvement = 0
            logger.info(f"🎉 NEW BEST! Cost: {cost:.4f} m")
            
            # Save new best
            best_result = TrialResult(
                iteration=iteration,
                cost=best_cost,
                failed=False,
                runtime_s=runtime,
                params=best_params,
                acquisition_value=-best_acq
            )
            write_best_csv(best_result, best_csv, param_names)
        else:
            evaluations_since_improvement += 1
            logger.info(f"Cost: {cost:.4f} m (Best: {best_cost:.4f} m)")
        
        # Create result
        result = TrialResult(
            iteration=iteration,
            cost=cost,
            failed=failed,
            runtime_s=runtime,
            params=params,
            acquisition_value=-best_acq
        )
        
        all_results.append(result)
        append_history_csv(result, history_csv, param_names)
        
        logger.info(f"Runtime: {runtime:.1f} s")
        
        # Early stopping checks
        if best_cost <= Config.TARGET_COST:
            logger.info(f"\n🎯 Target cost {Config.TARGET_COST} reached!")
            break
        
        if evaluations_since_improvement >= Config.PATIENCE:
            logger.info(f"\n⏱️  No improvement for {Config.PATIENCE} evaluations. Stopping.")
            break
    
    # Final summary
    logger.info("\n" + "="*70)
    logger.info("BAYESIAN OPTIMIZATION COMPLETE")
    logger.info("="*70)
    logger.info(f"Total evaluations: {len(all_results)}")
    logger.info(f"Successful evaluations: {sum(1 for r in all_results if not r.failed)}")
    logger.info(f"Best cost: {best_cost:.4f} m")
    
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
        description="Optimize Gazebo simulation parameters using Bayesian Optimization"
    )
    parser.add_argument(
        '--max-evals', type=int, default=Config.MAX_EVALS,
        help=f'Maximum number of evaluations (default: {Config.MAX_EVALS})'
    )
    parser.add_argument(
        '--n-initial', type=int, default=Config.N_INITIAL_POINTS,
        help=f'Number of random initial samples (default: {Config.N_INITIAL_POINTS})'
    )
    parser.add_argument(
        '--acquisition', type=str, default=Config.ACQUISITION_FUNC,
        choices=['EI', 'PI', 'LCB'],
        help=f'Acquisition function (default: {Config.ACQUISITION_FUNC})'
    )
    parser.add_argument(
        '--target-cost', type=float, default=Config.TARGET_COST,
        help=f'Target RMSE cost in rad/s (default: {Config.TARGET_COST})'
    )
    parser.add_argument(
        '--patience', type=int, default=Config.PATIENCE,
        help=f'Stop after N evaluations without improvement (default: {Config.PATIENCE})'
    )
    parser.add_argument(
        '--real-bag', type=str, default=Config.REAL_BAG_PATH,
        help='Path to real rosbag with /joint_states_smoothed'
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
    Config.N_INITIAL_POINTS = args.n_initial
    Config.ACQUISITION_FUNC = args.acquisition
    Config.TARGET_COST = args.target_cost
    Config.PATIENCE = args.patience
    Config.REAL_BAG_PATH = args.real_bag
    Config.CMDVEL_BAG_PATH = args.cmdvel_bag
    Config.OUTPUT_DIR = args.output_dir
    
    if args.verbose:
        logger.setLevel(logging.DEBUG)
    
    try:
        # Initialize ROS 2
        rclpy.init()

        # Run optimization (SciPy-based)
        optimize_scipy()
        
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
