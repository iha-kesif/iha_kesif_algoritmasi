#!/usr/bin/env python3
"""
Spawn UAV model in Gazebo Sim 10 (Jetty) using gz service API
Compatible with Gazebo Harmonic/Jetty
"""

import sys
import time
import subprocess
import argparse
import tempfile
import math
from pathlib import Path


def euler_to_quaternion(roll, pitch, yaw):
    """Convert roll, pitch, yaw (radians) to quaternion (w, x, y, z)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return w, x, y, z


def wait_for_service(service_name, timeout=30):
    """Wait for a Gazebo service to become available"""
    print(f"Waiting for service '{service_name}'...")
    start_time = time.time()
    
    while time.time() - start_time < timeout:
        try:
            result = subprocess.run(
                ['gz', 'service', '-l'],
                capture_output=True,
                text=True,
                timeout=5
            )
            
            if service_name in result.stdout:
                print(f"✓ Service '{service_name}' is available")
                return True
                
        except (subprocess.TimeoutExpired, subprocess.CalledProcessError) as e:
            print(f"  Checking... ({int(time.time() - start_time)}s elapsed)")
        
        time.sleep(1)
    
    print(f"✗ Timeout waiting for service '{service_name}'")
    return False


def read_sdf_file(sdf_path):
    """Read and return SDF file content"""
    try:
        with open(sdf_path, 'r') as f:
            return f.read()
    except Exception as e:
        print(f"✗ Error reading SDF file: {e}")
        return None


def spawn_model_via_service(world_name, model_name, sdf_content, pose="0 0 0.5 0 0 0"):
    """
    Spawn model using gz service command with create service
    Uses a temporary SDF file approach instead of inline SDF
    
    Args:
        world_name: Name of the Gazebo world
        model_name: Name to give the spawned model
        sdf_content: Full SDF XML content
        pose: Space-separated pose "x y z roll pitch yaw"
    """
    service_name = f"/world/{world_name}/create"
    
    # Parse pose
    pose_parts = pose.split()
    if len(pose_parts) != 6:
        print(f"✗ Invalid pose format. Expected 'x y z roll pitch yaw', got: {pose}")
        return False
    
    x, y, z, roll, pitch, yaw = map(float, pose_parts)
    qw, qx, qy, qz = euler_to_quaternion(roll, pitch, yaw)
    
    # Write SDF to temporary file
    with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as f:
        temp_sdf = f.name
        f.write(sdf_content)
    
    print(f"Spawning model '{model_name}' in world '{world_name}'...")
    print(f"  Position: ({x}, {y}, {z})")
    print(f"  Orientation RPY: ({roll}, {pitch}, {yaw})")
    print(f"  Orientation quat: (w={qw}, x={qx}, y={qy}, z={qz})")
    print(f"  Temp SDF: {temp_sdf}")
    
    success = False
    try:
        # Use gz service command with the world service  
        # Proper protobuf format for EntityFactory
        request_msg = (
            f'sdf_filename: "{temp_sdf}" name: "{model_name}" '
            f'pose: {{position: {{x: {x} y: {y} z: {z}}} '
            f'orientation: {{w: {qw} x: {qx} y: {qy} z: {qz}}}}}'
        )
        
        result = subprocess.run(
            [
                'gz', 'service',
                '-s', service_name,
                '--reqtype', 'gz.msgs.EntityFactory',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '5000',
                '--req', request_msg
            ],
            capture_output=True,
            text=True,
            timeout=10
        )
        
        if result.returncode == 0 and 'data: true' in result.stdout.lower():
            print(f"✓ Model '{model_name}' spawned successfully")
            success = True
        else:
            print(f"✗ Failed to spawn model. Return code: {result.returncode}")
            if result.stdout:
                print(f"  stdout: {result.stdout}")
            if result.stderr:
                print(f"  stderr: {result.stderr}")
            
    except subprocess.TimeoutExpired:
        print("✗ Service call timed out")
    except Exception as e:
        print(f"✗ Error calling service: {e}")
    
    finally:
        # Wait a bit for Gazebo to read the file before deleting
        if success:
            time.sleep(0.5)
        # Clean up temp file
        Path(temp_sdf).unlink(missing_ok=True)
    
    return success


def main():
    parser = argparse.ArgumentParser(
        description='Spawn UAV model in Gazebo Sim 10 (Jetty)'
    )
    parser.add_argument(
        '--world', '-w',
        default='runway_world',
        help='World name (default: runway_world)'
    )
    parser.add_argument(
        '--model-file', '-f',
        required=True,
        help='Path to SDF model file'
    )
    parser.add_argument(
        '--model-name', '-n',
        default='fixed_wing_uav',
        help='Name for the spawned model (default: fixed_wing_uav)'
    )
    parser.add_argument(
        '--pose', '-p',
        default='0 0 0.5 0 0 0',
        help='Spawn pose as "x y z roll pitch yaw" (default: "0 0 0.5 0 0 0")'
    )
    parser.add_argument(
        '--wait', '-t',
        type=int,
        default=5,
        help='Seconds to wait before spawning (default: 5)'
    )
    parser.add_argument(
        '--timeout',
        type=int,
        default=30,
        help='Service availability timeout in seconds (default: 30)'
    )
    
    args = parser.parse_args()
    
    # Verify model file exists
    model_path = Path(args.model_file)
    if not model_path.exists():
        print(f"✗ Model file not found: {args.model_file}")
        return 1
    
    # Wait before attempting spawn
    if args.wait > 0:
        print(f"Waiting {args.wait} seconds for Gazebo to initialize...")
        time.sleep(args.wait)
    
    # Wait for create service
    service_name = f"/world/{args.world}/create"
    if not wait_for_service(service_name, timeout=args.timeout):
        print(f"✗ Service '{service_name}' not available")
        return 1
    
    # Read SDF content
    sdf_content = read_sdf_file(model_path)
    if sdf_content is None:
        return 1
    
    # Spawn model
    if spawn_model_via_service(
        args.world,
        args.model_name,
        sdf_content,
        args.pose
    ):
        print("\n✓ Model spawn completed successfully")
        return 0
    else:
        print("\n✗ Model spawn failed")
        return 1


if __name__ == '__main__':
    sys.exit(main())
