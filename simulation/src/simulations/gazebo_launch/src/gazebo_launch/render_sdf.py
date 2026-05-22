#!/usr/bin/env python3
"""
Rendering script for wowbao.sdf Jinja2 template.
Loads parameters from physical_static.yaml and sim_params.yaml,
then renders wowbao.sdf.j2 to generate wowbao.sdf
"""

import yaml
from jinja2 import Environment, FileSystemLoader
import math
from pathlib import Path
import sys

try:
    from ament_index_python.packages import get_package_share_directory
    HAS_AMENT = True
except ImportError:
    HAS_AMENT = False

def render_sdf():
    """Load YAML parameters and render SDF template"""
    
    # Define paths
    if HAS_AMENT:
        try:
            gazebo_launch_pkg = get_package_share_directory('gazebo_launch')
            wowbao_description_pkg = get_package_share_directory('wowbao_description')
            
            config_dir = Path(gazebo_launch_pkg) / "config"
            urdf_dir = Path(wowbao_description_pkg) / "urdf"
            worlds_dir = Path(gazebo_launch_pkg) / "worlds"
        except Exception as e:
            print(f"Warning: Could not resolve ROS package paths: {e}")
            print("Using relative paths instead...")
            config_dir = Path(__file__).parent.parent / "config"
            urdf_dir = Path(__file__).parent.parent.parent / "wowbao_description" / "urdf"
            worlds_dir = Path(__file__).parent.parent / "worlds"
    else:
        # Fallback: use relative paths (for development/testing)
        config_dir = Path(__file__).parent.parent / "config"
        urdf_dir = Path(__file__).parent.parent.parent / "wowbao_description" / "urdf"
        worlds_dir = Path(__file__).parent.parent / "worlds"
    
    physical_static_path = config_dir / "physical_static.yaml"
    sim_params_path = config_dir / "sim_params.yaml"
    template_path = urdf_dir / "wowbao.sdf.j2"
    output_path = urdf_dir / "wowbao.sdf"
    
    # Validate paths
    for path in [physical_static_path, sim_params_path, template_path]:
        if not path.exists():
            print(f"Error: File not found: {path}", file=sys.stderr)
            return 1
    
    # Load YAML parameters
    print(f"Loading parameters from {physical_static_path}...")
    print(f"  → Absolute path: {physical_static_path.absolute()}")
    with open(physical_static_path) as f:
        physical_static = yaml.safe_load(f)
    
    print(f"Loading parameters from {sim_params_path}...")
    print(f"  → Absolute path: {sim_params_path.absolute()}")
    with open(sim_params_path) as f:
        sim_params = yaml.safe_load(f)
    
    # Debug: Print critical parameters directly from loaded YAML
    if sim_params and "actuators" in sim_params:
        print("\n🔍 DEBUG: Actuator parameters from YAML:")
        actuators = sim_params["actuators"]
        print(f"  max_effort: {actuators.get('max_effort', 'NOT FOUND')}")
        print(f"  damping_left: {actuators.get('damping_left', 'NOT FOUND')}")
        print(f"  damping_right: {actuators.get('damping_right', 'NOT FOUND')}")
        print(f"  friction_left: {actuators.get('friction_left', 'NOT FOUND')}")
        print(f"  friction_right: {actuators.get('friction_right', 'NOT FOUND')}")
    
    if sim_params and "physics" in sim_params:
        print("\n🔍 DEBUG: Physics parameters from YAML:")
        physics = sim_params["physics"]
        wheel_inertia = physics.get('wheel_inertia', [])
        if len(wheel_inertia) > 1:
            print(f"  wheel_inertia[1]: {wheel_inertia[1]}")
        else:
            print(f"  wheel_inertia: {wheel_inertia}")
    
    # Flatten nested YAML structure and extract parameters
    params = {}
    
    # Extract from physical_static
    if physical_static and "ros__parameters" in physical_static.get("/**", {}):
        ros_params = physical_static["/**"]["ros__parameters"]
        
        # Chassis parameters
        if "chassis" in ros_params:
            params["chassis_mass"] = ros_params["chassis"]["mass"]
            inertia = ros_params["chassis"]["inertia"]
            params["chassis_inertia_ixx"] = inertia[0]
            params["chassis_inertia_iyy"] = inertia[1]
            params["chassis_inertia_izz"] = inertia[2]
        
        # Wheel parameters
        if "wheels" in ros_params:
            params["wheel_radius"] = ros_params["wheels"]["radius_physical"]
            params["wheel_separation"] = ros_params["wheels"]["separation_physical"]
            params["max_velocity"] = ros_params["wheels"].get("max_velocity", 20.0)  
        # Sensor parameters
        if "sensors" in ros_params:
            params["imu_xyz"] = ros_params["sensors"]["imu_xyz"]
    
    # Extract from sim_params
    if sim_params:
        if "gazebo_launch" in sim_params:
            gazebo_params = sim_params["gazebo_launch"]
            params["spawn_x"] = gazebo_params.get("spawn_x", 0.5)
            params["spawn_y"] = gazebo_params.get("spawn_y", -0.5)
            params["spawn_z"] = gazebo_params.get("spawn_z", 0.5)
            params["real_time_factor"] = gazebo_params.get("real_time_factor", 1.0)
        
        if "physics" in sim_params:
            physics_params = sim_params["physics"]
            params["mu1"] = physics_params.get("mu1", 0.85)
            params["mu2"] = physics_params.get("mu2", 0.85)
            params["spinning_friction"] = physics_params.get("spinning_friction", 0.005)
            params["rolling_friction"] = physics_params.get("rolling_friction", 0.01)
            params["kp"] = physics_params.get("kp", 100000.0)
            params["kd"] = physics_params.get("kd", 1.0)
            params["min_depth"] = physics_params.get("min_depth", 0.001)
            params["slip1"] = physics_params.get("slip1", 0.01)
            params["slip2"] = physics_params.get("slip2", 0.01)
            params["soft_cfm"] = physics_params.get("soft_cfm", 0.001)
            params["soft_erp"] = physics_params.get("soft_erp", 0.2)
            # Robot physical parameters with defaults
            params["wheel_mass"] = physics_params.get("wheel_mass", 0.13878742388937267)
            params["ball_mass"] = physics_params.get("ball_mass", 0.0027757484777874534)
            params["wheel_x_pos"] = physics_params.get("wheel_x_pos", -0.05)
            params["ball_x_pos"] = physics_params.get("ball_x_pos", 0.067052)
            # Pass inertia as arrays (template expects wheel_inertia[0], wheel_inertia[1], etc.)
            params["wheel_inertia"] = physics_params.get("wheel_inertia", [3.67629328541386E-06, 5.80903210056483E-06, 3.6786318488588E-06])
            params["ball_inertia"] = physics_params.get("ball_inertia", [6.9393711944686335E-06, 6.9393711944686335E-06, 6.9393711944686335E-06])
            # Ball spring and damping: compute critical damping if not provided
            ball_spring_k = physics_params.get("ball_spring_k", 10000.0)
            ball_mass = physics_params.get("ball_mass", params.get("ball_mass", 0.0027757484777874534))
            # If user provided damping use it, otherwise compute c = 2*sqrt(k*m)
            ball_spring_damping = physics_params.get("ball_spring_damping", 2.0 * math.sqrt(ball_spring_k * ball_mass))
            params["ball_spring_k"] = ball_spring_k
            params["ball_spring_damping"] = ball_spring_damping

        if "actuators" in sim_params:
            actuator_params = sim_params["actuators"]
            params["damping_left"] = actuator_params.get("damping_left", 0.0)
            params["damping_right"] = actuator_params.get("damping_right", 0.0)
            params["friction_left"] = actuator_params.get("friction_left", 0.0)
            params["friction_right"] = actuator_params.get("friction_right", 0.0)
            params["max_effort"] = actuator_params.get("max_effort", 1.0)
            params["longitudinal_gain"] = actuator_params.get("longitudinal_gain", 1.0)
            params["yaw_gain"] = actuator_params.get("yaw_gain", 1.0)
            params["lateral_asymmetry"] = actuator_params.get("lateral_asymmetry", 0.0)
            # IMU noise parameters
            params["imu_gyro_std"] = actuator_params.get("imu_gyro_std", 0.01)
            params["imu_gyro_z_mean"] = actuator_params.get("imu_gyro_z_mean", 0.0)
            params["imu_gyro_z_bias_mean"] = actuator_params.get("imu_gyro_z_bias_mean", -0.03)
            params["imu_gyro_z_bias_stddev"] = actuator_params.get("imu_gyro_z_bias_stddev", 0.005)
    # Print loaded parameters
    print("\nLoaded parameters:")
    for key, value in sorted(params.items()):
        print(f"  {key}: {value}")
    
    # Render SDF template
    print(f"\nRendering template {template_path}...")
    env = Environment(loader=FileSystemLoader(str(urdf_dir)))
    template = env.get_template("wowbao.sdf.j2")
    rendered_sdf = template.render(**params)
    
    # Write output
    print(f"Writing output to {output_path}...")
    with open(output_path, "w") as f:
        f.write(rendered_sdf)
    
    print(f"✓ Successfully rendered {output_path}")
    
    # Render world template
    world_template_path = worlds_dir / "plate.world.j2"
    world_output_path = worlds_dir / "plate.world"
    
    if world_template_path.exists():
        print(f"\nRendering world template {world_template_path}...")
        
        # Extract world parameters from sim_params
        world_params = params.copy()
        if sim_params and "world" in sim_params:
            world_config = sim_params["world"]
            world_params["world_contact_surface_layer"] = world_config.get("contact_surface_layer", 0.001)
            world_params["world_cfm"] = world_config.get("cfm", 0.0006)
            world_params["world_erp"] = world_config.get("erp", 0.2)
            world_params["world_max_step_size"] = world_config.get("max_step_size", 0.001)
            world_params["world_iters"] = world_config.get("iters", 100)
            world_params["world_sor"] = world_config.get("sor", 1.3)
        
        # Use same params as physics (robot) parameters
        world_params["world_mu1"] = params.get("mu1", 0.85)
        world_params["world_mu2"] = params.get("mu2", 0.85)
        world_params["world_slip1"] = params.get("slip1", 0.01)
        world_params["world_slip2"] = params.get("slip2", 0.01)
        world_params["world_kp"] = params.get("kp", 1e8)
        world_params["world_kd"] = params.get("kd", 1e4)
        world_params["world_min_depth"] = params.get("min_depth", 0.001)
        world_params["world_spinning_friction"] = params.get("spinning_friction", 0.005)
        world_params["world_rolling_friction"] = params.get("rolling_friction", 0.01)
        world_params["world_soft_cfm"] = params.get("soft_cfm", 0.001)
        world_params["world_soft_erp"] = params.get("soft_erp", 0.2)
        
        env = Environment(loader=FileSystemLoader(str(worlds_dir)))
        world_template = env.get_template("plate.world.j2")
        rendered_world = world_template.render(**world_params)
        
        print(f"Writing output to {world_output_path}...")
        with open(world_output_path, "w") as f:
            f.write(rendered_world)
        
        print(f"✓ Successfully rendered {world_output_path}")
    else:
        print(f"Warning: World template not found at {world_template_path}")
    
    return 0


if __name__ == "__main__":
    sys.exit(render_sdf())
