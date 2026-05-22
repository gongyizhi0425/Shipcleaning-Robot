#!/usr/bin/env python3
"""
run_sequential_optimization.py

Sequential optimizer that runs actuator optimization followed by physics optimization.
Automatically updates sim_params.yaml with best results after each stage.

Usage:
    python3 src/scripts/run_sequential_optimization.py 
"""

import os
import sys
import json
import yaml
import subprocess
import argparse
import logging
from pathlib import Path
from typing import Dict, Optional
from datetime import datetime

# ============================================================================
# CONFIGURATION
# ============================================================================

class Config:
    """Configuration for sequential optimization."""
    
    # Paths (adjust for Docker or local environment)
    SIM_PARAMS_YAML = "/root/ros2_ws/src/simulations/gazebo_launch/config/sim_params.yaml"
    ACTUATOR_OPTIMIZER = "/root/ros2_ws/src/scripts/sim_actuator_optimizer.py"
    PHYSICS_OPTIMIZER = "/root/ros2_ws/src/scripts/sim_physics_optimizer.py"
    
    # Output directory (results will be in timestamped subdirs)
    OUTPUT_BASE = "/root/ros2_ws/optimization_results"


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


def set_nested_value(data: Dict, key_path: str, value):
    """Set nested dictionary value using dot notation.
    
    Supports array indices: "physics.wheel_inertia.0" 
    """
    keys = key_path.split('.')
    current = data
    for key in keys[:-1]:
        if key.isdigit():
            key = int(key)
        else:
            if key not in current:
                current[key] = {}
        current = current[key]
    
    last_key = keys[-1]
    if last_key.isdigit():
        current[int(last_key)] = value
    else:
        current[last_key] = value


def get_nested_value(data: Dict, key_path: str, default=None):
    """Get nested dictionary value using dot notation."""
    keys = key_path.split('.')
    current = data
    for key in keys:
        if key.isdigit():
            key = int(key)
            if not isinstance(current, list) or key >= len(current):
                return default
        else:
            if not isinstance(current, dict) or key not in current:
                return default
        current = current[key]
    return current


# ============================================================================
# RESULT LOADING
# ============================================================================

def find_latest_run_dir(optimizer_output_dir: str) -> Optional[str]:
    """Find the latest run directory in the optimizer output directory.
    
    Args:
        optimizer_output_dir: Directory containing run_YYYYMMDD_HHMMSS folders
        
    Returns:
        Path to latest run directory or None if not found
    """
    if not os.path.exists(optimizer_output_dir):
        logger.error(f"Output directory does not exist: {optimizer_output_dir}")
        return None
    
    # Find all run_* directories
    run_dirs = [d for d in os.listdir(optimizer_output_dir) 
                if d.startswith('run_') and os.path.isdir(os.path.join(optimizer_output_dir, d))]
    
    if not run_dirs:
        logger.error(f"No run directories found in {optimizer_output_dir}")
        return None
    
    # Sort by name (which is timestamp-based) and get latest
    run_dirs.sort()
    latest_run = run_dirs[-1]
    latest_path = os.path.join(optimizer_output_dir, latest_run)
    
    logger.info(f"Found latest run: {latest_run}")
    return latest_path


def load_best_params(run_dir: str) -> Optional[Dict]:
    """Load best parameters from optimizer run directory.
    
    Args:
        run_dir: Path to run_YYYYMMDD_HHMMSS directory
        
    Returns:
        Dictionary of best parameters or None if not found
    """
    best_json_path = os.path.join(run_dir, "best.json")
    
    if not os.path.exists(best_json_path):
        logger.error(f"best.json not found in {run_dir}")
        return None
    
    try:
        with open(best_json_path, 'r') as f:
            best_data = json.load(f)
        
        # best.json contains a list with one element
        if isinstance(best_data, list) and len(best_data) > 0:
            result = best_data[0]
            params = result.get('params', {})
            cost = result.get('cost', float('inf'))
            iteration = result.get('iteration', 0)
            
            logger.info(f"Loaded best parameters from iteration {iteration}")
            logger.info(f"Best cost: {cost:.6f}")
            logger.info(f"Number of parameters: {len(params)}")
            
            return params
        else:
            logger.error(f"Invalid format in best.json")
            return None
            
    except Exception as e:
        logger.error(f"Error loading best.json: {e}")
        return None


# ============================================================================
# PARAMETER UPDATING
# ============================================================================

def update_sim_params_yaml(params: Dict[str, float], yaml_path: str):
    """Update sim_params.yaml with optimized parameters.
    
    Args:
        params: Dictionary of parameters (with dot notation keys)
        yaml_path: Path to sim_params.yaml
    """
    logger.info(f"Updating {yaml_path} with {len(params)} parameters...")
    
    # Load current YAML
    sim_params = load_yaml(yaml_path)
    
    # Update each parameter
    for key, value in params.items():
        logger.info(f"  {key}: {value}")
        set_nested_value(sim_params, key, value)
    
    # Save updated YAML
    save_yaml(sim_params, yaml_path)
    logger.info(f"✅ Successfully updated {yaml_path}")


def create_backup(yaml_path: str) -> str:
    """Create timestamped backup of sim_params.yaml.
    
    Args:
        yaml_path: Path to sim_params.yaml
        
    Returns:
        Path to backup file
    """
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup_path = yaml_path.replace(".yaml", f"_backup_{timestamp}.yaml")
    
    import shutil
    shutil.copy2(yaml_path, backup_path)
    logger.info(f"📋 Created backup: {backup_path}")
    
    return backup_path


# ============================================================================
# OPTIMIZER EXECUTION
# ============================================================================

def run_optimizer(script_path: str, max_evals: Optional[int], optimizer_name: str) -> bool:
    """Run an optimizer script.
    
    Args:
        script_path: Path to optimizer script
        max_evals: Maximum number of evaluations (None = use optimizer's default)
        optimizer_name: Name for logging
        
    Returns:
        True if successful, False otherwise
    """
    logger.info("="*70)
    logger.info(f"STARTING {optimizer_name.upper()}")
    logger.info("="*70)
    
    cmd = ["python3", script_path]
    
    # Only add --max-evals if explicitly provided
    if max_evals is not None:
        cmd.extend(["--max-evals", str(max_evals)])
        logger.info(f"Using max_evals: {max_evals}")
    else:
        logger.info(f"Using optimizer's default max_evals")
    
    logger.info(f"Command: {' '.join(cmd)}")
    
    try:
        # Run optimizer and stream output
        process = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1
        )
        
        # Stream output in real-time
        for line in process.stdout:
            print(line, end='')
        
        # Wait for completion
        return_code = process.wait()
        
        if return_code == 0:
            logger.info(f"✅ {optimizer_name} completed successfully")
            return True
        else:
            logger.error(f"❌ {optimizer_name} failed with exit code {return_code}")
            return False
            
    except KeyboardInterrupt:
        logger.warning(f"⚠️ {optimizer_name} interrupted by user")
        process.terminate()
        process.wait(timeout=10)
        return False
        
    except Exception as e:
        logger.error(f"❌ Error running {optimizer_name}: {e}")
        return False


# ============================================================================
# MAIN SEQUENTIAL OPTIMIZATION
# ============================================================================

def run_sequential_optimization(
    actuator_max_evals: Optional[int],
    physics_max_evals: Optional[int],
    sim_params_path: str,
    actuator_script: str,
    physics_script: str
):
    """Run sequential optimization: actuators then physics.
    
    Args:
        actuator_max_evals: Max evaluations for actuator optimization (None = use default)
        physics_max_evals: Max evaluations for physics optimization (None = use default)
        sim_params_path: Path to sim_params.yaml
        actuator_script: Path to actuator optimizer
        physics_script: Path to physics optimizer
    """
    start_time = datetime.now()
    
    logger.info("="*70)
    logger.info("SEQUENTIAL OPTIMIZATION PIPELINE")
    logger.info("="*70)
    logger.info(f"Start time: {start_time.strftime('%Y-%m-%d %H:%M:%S')}")
    logger.info(f"Actuator evaluations: {actuator_max_evals if actuator_max_evals else 'default'}")
    logger.info(f"Physics evaluations: {physics_max_evals if physics_max_evals else 'default'}")
    logger.info(f"Target YAML: {sim_params_path}")
    logger.info("="*70)
    
    # Create initial backup
    initial_backup = create_backup(sim_params_path)
    
    # ========================================================================
    # STAGE 1: ACTUATOR OPTIMIZATION
    # ========================================================================
    
    logger.info("\n" + "="*70)
    logger.info("STAGE 1: ACTUATOR OPTIMIZATION")
    logger.info("="*70)
    
    actuator_success = run_optimizer(
        actuator_script,
        actuator_max_evals,
        "Actuator Optimizer"
    )
    
    if not actuator_success:
        logger.error("❌ Actuator optimization failed. Aborting pipeline.")
        return False
    
    # Load and apply best actuator parameters
    actuator_output_dir = os.path.join(Config.OUTPUT_BASE, "actuator_optimizer")
    actuator_run_dir = find_latest_run_dir(actuator_output_dir)
    
    if actuator_run_dir is None:
        logger.error("❌ Could not find actuator optimization results. Aborting.")
        return False
    
    actuator_params = load_best_params(actuator_run_dir)
    
    if actuator_params is None:
        logger.error("❌ Could not load best actuator parameters. Aborting.")
        return False
    
    # Backup before updating
    create_backup(sim_params_path)
    
    # Update sim_params.yaml with best actuator parameters
    update_sim_params_yaml(actuator_params, sim_params_path)
    
    logger.info("✅ Stage 1 complete: Actuator parameters applied")
    
    # ========================================================================
    # STAGE 2: PHYSICS OPTIMIZATION
    # ========================================================================
    
    logger.info("\n" + "="*70)
    logger.info("STAGE 2: PHYSICS OPTIMIZATION")
    logger.info("="*70)
    logger.info("Starting physics optimization with updated actuator parameters...")
    
    physics_success = run_optimizer(
        physics_script,
        physics_max_evals,
        "Physics Optimizer"
    )
    
    if not physics_success:
        logger.error("❌ Physics optimization failed.")
        logger.info("Note: Actuator parameters are already applied to sim_params.yaml")
        return False
    
    # Load and apply best physics parameters
    physics_output_dir = os.path.join(Config.OUTPUT_BASE, "physics_optimizer")
    physics_run_dir = find_latest_run_dir(physics_output_dir)
    
    if physics_run_dir is None:
        logger.error("❌ Could not find physics optimization results.")
        return False
    
    physics_params = load_best_params(physics_run_dir)
    
    if physics_params is None:
        logger.error("❌ Could not load best physics parameters.")
        return False
    
    # Backup before final update
    create_backup(sim_params_path)
    
    # Update sim_params.yaml with best physics parameters
    update_sim_params_yaml(physics_params, sim_params_path)
    
    logger.info("✅ Stage 2 complete: Physics parameters applied")
    
    # ========================================================================
    # FINAL SUMMARY
    # ========================================================================
    
    end_time = datetime.now()
    duration = end_time - start_time
    
    logger.info("\n" + "="*70)
    logger.info("SEQUENTIAL OPTIMIZATION COMPLETE")
    logger.info("="*70)
    logger.info(f"Total duration: {duration}")
    logger.info(f"Actuator run: {actuator_run_dir}")
    logger.info(f"Physics run: {physics_run_dir}")
    logger.info(f"Initial backup: {initial_backup}")
    logger.info(f"Final parameters: {sim_params_path}")
    logger.info("="*70)
    
    return True


# ============================================================================
# MAIN ENTRY POINT
# ============================================================================

def main():
    """Main entry point."""
    parser = argparse.ArgumentParser(
        description="Sequential optimization: actuators → physics"
    )
    
    parser.add_argument(
        '--actuator-evals', type=int, default=None,
        help='Max evaluations for actuator optimization (default: use optimizer\'s default)'
    )
    parser.add_argument(
        '--physics-evals', type=int, default=None,
        help='Max evaluations for physics optimization (default: use optimizer\'s default)'
    )
    parser.add_argument(
        '--sim-params', type=str, default=Config.SIM_PARAMS_YAML,
        help='Path to sim_params.yaml'
    )
    parser.add_argument(
        '--actuator-script', type=str, default=Config.ACTUATOR_OPTIMIZER,
        help='Path to actuator optimizer script'
    )
    parser.add_argument(
        '--physics-script', type=str, default=Config.PHYSICS_OPTIMIZER,
        help='Path to physics optimizer script'
    )
    parser.add_argument(
        '--skip-actuator', action='store_true',
        help='Skip actuator optimization (only run physics)'
    )
    parser.add_argument(
        '--skip-physics', action='store_true',
        help='Skip physics optimization (only run actuator)'
    )
    
    args = parser.parse_args()
    
    # Validate paths
    if not os.path.exists(args.sim_params):
        logger.error(f"sim_params.yaml not found: {args.sim_params}")
        return 1
    
    if not args.skip_actuator and not os.path.exists(args.actuator_script):
        logger.error(f"Actuator script not found: {args.actuator_script}")
        return 1
    
    if not args.skip_physics and not os.path.exists(args.physics_script):
        logger.error(f"Physics script not found: {args.physics_script}")
        return 1
    
    try:
        # Run single optimizer if skip flag is set
        if args.skip_actuator and not args.skip_physics:
            logger.info("Running physics optimization only...")
            success = run_optimizer(args.physics_script, args.physics_evals, "Physics Optimizer")
            if success:
                physics_output_dir = os.path.join(Config.OUTPUT_BASE, "physics_optimizer")
                physics_run_dir = find_latest_run_dir(physics_output_dir)
                if physics_run_dir:
                    physics_params = load_best_params(physics_run_dir)
                    if physics_params:
                        create_backup(args.sim_params)
                        update_sim_params_yaml(physics_params, args.sim_params)
            return 0 if success else 1
        
        elif args.skip_physics and not args.skip_actuator:
            logger.info("Running actuator optimization only...")
            success = run_optimizer(args.actuator_script, args.actuator_evals, "Actuator Optimizer")
            if success:
                actuator_output_dir = os.path.join(Config.OUTPUT_BASE, "actuator_optimizer")
                actuator_run_dir = find_latest_run_dir(actuator_output_dir)
                if actuator_run_dir:
                    actuator_params = load_best_params(actuator_run_dir)
                    if actuator_params:
                        create_backup(args.sim_params)
                        update_sim_params_yaml(actuator_params, args.sim_params)
            return 0 if success else 1
        
        elif args.skip_actuator and args.skip_physics:
            logger.error("Cannot skip both optimizers!")
            return 1
        
        else:
            # Run full sequential optimization
            success = run_sequential_optimization(
                actuator_max_evals=args.actuator_evals,
                physics_max_evals=args.physics_evals,
                sim_params_path=args.sim_params,
                actuator_script=args.actuator_script,
                physics_script=args.physics_script
            )
            return 0 if success else 1
        
    except KeyboardInterrupt:
        logger.warning("\n⚠️ Optimization interrupted by user")
        return 130
    
    except Exception as e:
        logger.error(f"❌ Fatal error: {e}", exc_info=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
