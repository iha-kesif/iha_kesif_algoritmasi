#!/usr/bin/env python3
"""
Spawn vegetation models (trees and bushes) in Gazebo world.
"""

import argparse
import math
import random
import subprocess
import sys
import tempfile
import time
import os


def spawn_vegetation(world_name, count=50, area_size=400):
    """
    Spawn vegetation models randomly in the world.
    
    Args:
        world_name: Name of the Gazebo world
        count: Number of vegetation models to spawn
        area_size: Size of the spawn area (meters, centered at origin)
    """
    # Available vegetation models
    vegetation_models = [
        "bush_0", "bush_1", "bush_2", "bush_3", "bush_4", "bush_5",
        "tree_1", "tree_2", "tree_3", "tree_4", "tree_5", 
        "tree_6", "tree_7", "tree_8", "tree_9", "palm_tree"
    ]
    
    print(f"🌳 Spawning {count} vegetation models...")
    
    spawned = 0
    failed = 0
    
    for i in range(count):
        # Random model selection
        model_name = random.choice(vegetation_models)
        
        # Random position within area
        x = random.uniform(-area_size/2, area_size/2)
        y = random.uniform(-area_size/2, area_size/2)
        z = 0.0  # Ground level
        
        # Random rotation (yaw only)
        yaw = random.uniform(0, 2 * math.pi)
        
        # Instance name
        instance_name = f"{model_name}_{i}"
        model_uri = f"model://gazebo-vegetation/{model_name}"
        
        # Create SDF content
        sdf_content = f'''<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{instance_name}">
    <static>true</static>
    
    <include>
      <uri>{model_uri}</uri>
    </include>
    
  </model>
</sdf>
'''
        
        # Write to temporary file
        with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as f:
            temp_sdf = f.name
            f.write(sdf_content)
        
        try:
            service_name = f"/world/{world_name}/create"
            
            # Build request message
            request_msg = f'sdf_filename: "{temp_sdf}" name: "{instance_name}" pose: {{position: {{x: {x} y: {y} z: {z}}} orientation: {{x: 0 y: 0 z: {math.sin(yaw/2)} w: {math.cos(yaw/2)}}}}}'
            
            # Call gz service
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
                spawned += 1
                print(f"  [{spawned}/{count}] ✓ {model_name}_{i} at ({x:.1f}, {y:.1f})")
            else:
                failed += 1
                print(f"  [{i+1}/{count}] ✗ Failed: {model_name}")
                
        except subprocess.TimeoutExpired:
            failed += 1
            print(f"  [{i+1}/{count}] ✗ Timeout: {model_name}")
        except Exception as e:
            failed += 1
            print(f"  [{i+1}/{count}] ✗ Error: {e}")
        finally:
            # Small delay between spawns
            time.sleep(0.1)
            try:
                os.unlink(temp_sdf)
            except OSError:
                pass
    
    print(f"\n✅ Completed: {spawned} spawned, {failed} failed")


def main():
    parser = argparse.ArgumentParser(
        description="Spawn vegetation models in Gazebo world"
    )
    parser.add_argument(
        "--world",
        type=str,
        default="ytu_world",
        help="Gazebo world name (default: ytu_world)"
    )
    parser.add_argument(
        "--count",
        type=int,
        default=50,
        help="Number of vegetation models to spawn (default: 50)"
    )
    parser.add_argument(
        "--area",
        type=int,
        default=400,
        help="Spawn area size in meters (default: 400)"
    )
    
    args = parser.parse_args()
    
    print(f"🌳 Vegetation Spawner")
    print(f"   World: {args.world}")
    print(f"   Count: {args.count}")
    print(f"   Area: {args.area}x{args.area}m\n")
    
    spawn_vegetation(args.world, args.count, args.area)


if __name__ == "__main__":
    main()
