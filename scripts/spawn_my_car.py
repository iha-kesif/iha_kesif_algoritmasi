#!/usr/bin/env python3
"""
Spawn my_car model in Gazebo for testing
"""

import sys
import os
from pathlib import Path

# Add scripts directory to path to import spawn_model
script_dir = Path(__file__).parent
sys.path.insert(0, str(script_dir))

from spawn_model import spawn_model_via_service, read_sdf_file, wait_for_service
import argparse
import time


def main():
    parser = argparse.ArgumentParser(
        description='Spawn my_car model in Gazebo for testing'
    )
    parser.add_argument(
        '--world', '-w',
        default='runway_world',
        help='World name (default: runway_world)'
    )
    parser.add_argument(
        '--name', '-n',
        default='my_car',
        help='Model instance name (default: my_car)'
    )
    parser.add_argument(
        '--pose', '-p',
        default='4.5 2 0 1.57 0 0',
        help='Spawn pose as "x y z roll pitch yaw" (default: "4.5 2 0 1.57 0 0")'
    )
    parser.add_argument(
        '--wait-init', '-t',
        type=int,
        default=3,
        help='Seconds to wait for Gazebo initialization (default: 3)'
    )
    
    args = parser.parse_args()
    
    # Get workspace root
    ws_root = Path(__file__).parent.parent
    model_file = ws_root / 'worlds' / 'models' / 'my_car' / 'model.sdf'
    
    if not model_file.exists():
        print(f"✗ Model file not found: {model_file}")
        return 1
    
    print("=" * 50)
    print("Spawning my_car in Gazebo")
    print("=" * 50)
    print(f"World: {args.world}")
    print(f"Model Name: {args.name}")
    print(f"Pose: {args.pose}")
    print(f"Model File: {model_file}")
    print()
    
    # Wait for Gazebo
    if args.wait_init > 0:
        print(f"Waiting {args.wait_init} seconds for Gazebo to initialize...")
        time.sleep(args.wait_init)
    
    # Wait for service
    service_name = f"/world/{args.world}/create"
    if not wait_for_service(service_name, timeout=30):
        print(f"✗ Gazebo service '{service_name}' not available")
        print("Make sure Gazebo is running with the correct world")
        return 1
    
    # Read SDF
    sdf_content = read_sdf_file(str(model_file))
    if sdf_content is None:
        return 1
    
    # Spawn model
    print()
    if spawn_model_via_service(args.world, args.name, sdf_content, args.pose):
        print()
        print("=" * 50)
        print("✓ my_car spawned successfully!")
        print("=" * 50)
        return 0
    else:
        print()
        print("✗ Failed to spawn my_car")
        return 1


if __name__ == '__main__':
    sys.exit(main())
