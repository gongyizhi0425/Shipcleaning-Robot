#!/usr/bin/env python3

import yaml
from jinja2 import Environment, FileSystemLoader
from pathlib import Path
import sys
import math
import builtins

try:
    from ament_index_python.packages import get_package_share_directory
    HAS_AMENT = True
except ImportError:
    HAS_AMENT = False

def render_sdf_hull():
    """Load YAML parameters and render SDF templates for hull scenario"""
    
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
        # Workspace layout:
        #   simulations/gazebo_launch/src/gazebo_launch/render_sdf_hull.py
        # Package root is two levels up: simulations/gazebo_launch
        gazebo_launch_root = Path(__file__).resolve().parents[2]
        simulations_root = gazebo_launch_root.parent
        config_dir = gazebo_launch_root / "config"
        worlds_dir = gazebo_launch_root / "worlds"
        urdf_dir = simulations_root / "wowbao_description" / "urdf"
    
    # Load parameter files
    physical_static_path = config_dir / "physical_static.yaml"
    sim_params_path = config_dir / "sim_params_hull.yaml"
    
    # Validate paths
    for path in [physical_static_path, sim_params_path]:
        if not path.exists():
            print(f"Error: Required config file not found: {path}", file=sys.stderr)
            return 1
    
    # Load YAML parameters
    print(f"Loading parameters from {physical_static_path}...")
    with open(physical_static_path) as f:
        physical_static = yaml.safe_load(f)
    
    print(f"Loading parameters from {sim_params_path}...")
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
    

    # Flatten parameters into a single context dictionary
    params = {}
    
    # Extract from physical_static (ROS param style)
    if physical_static and "/**" in physical_static and "ros__parameters" in physical_static["/**"]:
        ros_params = physical_static["/**"]["ros__parameters"]
        
        if "chassis" in ros_params:
            params["chassis_mass"] = ros_params["chassis"]["mass"]
            inertia = ros_params["chassis"]["inertia"]
            params["chassis_inertia_ixx"] = inertia[0]
            params["chassis_inertia_iyy"] = inertia[1]
            params["chassis_inertia_izz"] = inertia[2]
        
        if "wheels" in ros_params:
            params["wheel_radius"] = ros_params["wheels"]["radius_physical"]
            params["wheel_separation"] = ros_params["wheels"]["separation_physical"]
            params["max_velocity"] = ros_params["wheels"].get("max_velocity", 20.0)
        
        if "sensors" in ros_params:
            params["imu_xyz"] = ros_params["sensors"]["imu_xyz"]
    
    # Extract from sim_params_hull.yaml
    if sim_params:
        # Gazebo launch parameters (including hull pose)
        if "gazebo_launch" in sim_params:
            gz = sim_params["gazebo_launch"]
            params.update({
                'spawn_x': gz.get('spawn_x', 0.0),
                'spawn_y': gz.get('spawn_y', 2.55),
                'spawn_z': gz.get('spawn_z', 4.55),
                'spawn_roll': gz.get('spawn_roll', 0.0),
                'spawn_pitch': gz.get('spawn_pitch', 0.0),
                'spawn_yaw': gz.get('spawn_yaw', 0.0),
                'real_time_factor': gz.get('real_time_factor', 1.0),
                'spawn_delay': gz.get('spawn_delay', 0.0),
                
            })
        
        # Physics parameters (for both robot and world surface)
        # 过阻尼接触：有法向力（摩擦力需要）+ 无弹跳
        if "physics" in sim_params:
            phys = sim_params["physics"]
            params.update({
                'mu1': phys.get('mu1', 0.85),
                'mu2': phys.get('mu2', 0.85),
                'ball_mu1': phys.get('ball_mu1', 0.5),
                'ball_mu2': phys.get('ball_mu2', 0.5),
                'spinning_friction': phys.get('spinning_friction', 0.005),
                'rolling_friction': phys.get('rolling_friction', 0.01),
                # 过阻尼：kp 和 kd 同量级，kd/kp ≈ 1
                'kp': phys.get('kp', 100000.0),         # 足够产生法向力
                'kd': phys.get('kd', 100000.0),         # 极高阻尼（过阻尼）
                'min_depth': phys.get('min_depth', 0.001),  # 小穿透，快速产生接触力
                'slip1': phys.get('slip1', 0.05),
                'slip2': phys.get('slip2', 0.05),
                'soft_cfm': phys.get('soft_cfm', 0.001),
                'soft_erp': phys.get('soft_erp', 0.2),
                'wheel_mass': phys.get('wheel_mass', 0.13878742388937267),
                'ball_mass': phys.get('ball_mass', 0.0027757484777874534),
                'wheel_x_pos': phys.get('wheel_x_pos', -0.05),
                'ball_x_pos': phys.get('ball_x_pos', 0.067052),
                'wheel_inertia': phys.get('wheel_inertia', [3.676e-6, 5.809e-6, 3.678e-6]),
                'ball_inertia': phys.get('ball_inertia', [6.939e-6, 6.939e-6, 6.939e-6]),
            })
            
        # Actuator parameters
        if "actuators" in sim_params:
            act = sim_params["actuators"]
            params.update({
                'damping_left': act.get('damping_left', 0.0),
                'damping_right': act.get('damping_right', 0.0),
                'friction_left': act.get('friction_left', 0.0),
                'friction_right': act.get('friction_right', 0.0),
                'max_effort': act.get('max_effort', 1.0),
                'longitudinal_gain': act.get('longitudinal_gain', 1.0),
                'yaw_gain': act.get('yaw_gain', 1.0),
                'lateral_asymmetry': act.get('lateral_asymmetry', 0.0),
                'imu_gyro_std': act.get('imu_gyro_std', 0.01),
                'imu_gyro_z_mean': act.get('imu_gyro_z_mean', 0.0),
                'imu_gyro_z_bias_mean': act.get('imu_gyro_z_bias_mean', -0.03),
                'imu_gyro_z_bias_stddev': act.get('imu_gyro_z_bias_stddev', 0.005),
            })
    
    # Print loaded parameters
    print("\nLoaded parameters:")
    for key, value in sorted(params.items()):
        print(f"  {key}: {value}")
    
    # 1. Render robot SDF: wowbao_hull.sdf
    template_path = urdf_dir / "wowbao_hull.sdf.j2"
    output_path = urdf_dir / "wowbao_hull.sdf"
    
    if template_path.exists():
        print(f"\nRendering robot template {template_path}...")
        env = Environment(loader=FileSystemLoader(str(urdf_dir)))
        template = env.get_template("wowbao_hull.sdf.j2")
        rendered_sdf = template.render(**params)
        
        with open(output_path, "w") as f:
            f.write(rendered_sdf)
        print(f"✓ Successfully rendered {output_path}")
    else:
        print(f"Error: Robot template not found: {template_path}", file=sys.stderr)
        return 1

    # 2. Render WORLD: hull.world
    world_template_path = worlds_dir / "hull.world.j2"
    world_output_path = worlds_dir / "hull.world"
    
    if world_template_path.exists():
        print(f"\nRendering world template {world_template_path}...")
        
        # Build world-specific parameters
        world_params = {}
        
      # Hull pose & geometry - use defaults (not from config)
        # These will use the default values in hull.world.j2 template
        world_params.update({
            'hull_x': 0,
            'hull_y': 0,
            'hull_z_offset': 2.5,
            'hull_roll': 0,
            'hull_pitch': 0,
            'hull_yaw': 0,
            'hull_L': 10.0,
            'hull_W': 5.0,
            'hull_H': 5.0,
        })
        

        # World physics engine settings
        if sim_params and "world" in sim_params:
            w = sim_params["world"]
            world_params.update({
                'world_max_step_size': w.get('max_step_size', 0.0005),
                'world_cfm': w.get('cfm', 0.00001),
                'world_erp': w.get('erp', 0.2),
                'world_contact_surface_layer': w.get('contact_surface_layer', 0.001),
                'real_time_factor': params.get('real_time_factor', 1.0),
            })
        else:
            world_params.update({
                'world_max_step_size': 0.0005,
                'world_cfm': 0.00001,
                'world_erp': 0.2,
                'world_contact_surface_layer': 0.001,
                'real_time_factor': 1.0,
            })
        
        # Map robot physics to world surface parameters (standard naming)

        world_params.update({
            'world_mu1': params.get('mu1', 1.0),
            'world_mu2': params.get('mu2', 0.8),
            'world_slip1': params.get('slip1', 0.1),
            'world_slip2': params.get('slip2', 0.1),
            'world_rolling_friction': params.get('rolling_friction', 0.01),
            'world_spinning_friction': params.get('spinning_friction', 0.005),
            # 过阻尼：kp = kd
            'world_kp': params.get('kp', 92139.84741091501),
            'world_kd': params.get('kd', 1460.9813941946552),
            'world_min_depth': params.get('min_depth', 0.001),
            'world_soft_cfm': params.get('soft_cfm', 0.001),
            'world_soft_erp': params.get('soft_erp', 0.2),
        })
        
        # Inject math and builtins for Jinja2
        env = Environment(loader=FileSystemLoader(str(worlds_dir)))
        env.globals.update({
            name: getattr(math, name)
            for name in dir(math)
            if not name.startswith('_') and callable(getattr(math, name))
        })
        env.globals.update({
            'max': builtins.max,
            'min': builtins.min,
            'abs': builtins.abs,
            'round': builtins.round,
            'sum': builtins.sum,
            'len': builtins.len,
            'str': builtins.str,
            'float': builtins.float,
            'int': builtins.int,
        })
        
        # Render and save
        world_template = env.get_template("hull.world.j2")
        rendered_world = world_template.render(**world_params)
        
        with open(world_output_path, "w") as f:
            f.write(rendered_world)
        print(f"✓ Successfully rendered {world_output_path}")
    else:
        print(f"Error: World template not found: {world_template_path}", file=sys.stderr)
        return 1
    
    return 0


if __name__ == "__main__":
    sys.exit(render_sdf_hull())