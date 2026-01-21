#!/usr/bin/env python3
"""
GeoTIFF Terrain Generator
Generates a sample terrain heightmap with Ankara region characteristics
for use in Gazebo simulation
"""

import numpy as np
from PIL import Image
import os

def generate_terrain_heightmap(width=1024, height=1024, output_path='terrain_heightmap.png'):
    """
    Generate a realistic terrain heightmap for Ankara region
    
    Args:
        width: Width of the heightmap in pixels
        height: Height of the heightmap in pixels
        output_path: Output file path for the PNG heightmap
    """
    print(f"Generating {width}x{height} terrain heightmap...")
    
    # Create coordinate grids
    x = np.linspace(0, 10, width)
    y = np.linspace(0, 10, height)
    X, Y = np.meshgrid(x, y)
    
    # Base elevation - gentle rolling hills
    base_elevation = 800 + 50 * np.sin(X * 0.5) * np.cos(Y * 0.5)
    
    # Add some hills
    hills = 30 * np.sin(X * 1.2) * np.sin(Y * 1.5)
    hills += 20 * np.sin(X * 2.1 + 1) * np.sin(Y * 1.8 + 0.5)
    
    # Add noise for realistic terrain texture
    noise = np.random.randn(height, width) * 2
    
    # Add runway area - flat region in the center
    runway_mask = np.exp(-((X - 5)**2 / 2 + (Y - 5)**2 / 2))
    runway_flat = runway_mask * 50  # Flatten the runway area
    
    # Combine all elevation components
    elevation = base_elevation + hills + noise - runway_flat
    
    # Normalize to 0-255 range for PNG (16-bit grayscale)
    elevation_min = elevation.min()
    elevation_max = elevation.max()
    elevation_normalized = ((elevation - elevation_min) / (elevation_max - elevation_min) * 65535).astype(np.uint16)
    
    # Create 16-bit grayscale image
    img = Image.fromarray(elevation_normalized, mode='I;16')
    img.save(output_path)
    
    print(f"Heightmap saved to: {output_path}")
    print(f"Elevation range: {elevation_min:.2f}m to {elevation_max:.2f}m")
    
    # Also create an 8-bit version for visualization
    elevation_8bit = ((elevation - elevation_min) / (elevation_max - elevation_min) * 255).astype(np.uint8)
    img_8bit = Image.fromarray(elevation_8bit, mode='L')
    preview_path = output_path.replace('.png', '_preview.png')
    img_8bit.save(preview_path)
    print(f"Preview saved to: {preview_path}")
    
    return elevation_min, elevation_max

def generate_terrain_metadata(heightmap_path, min_elevation, max_elevation):
    """Generate metadata file for the terrain"""
    metadata = f"""# Terrain Metadata
# Generated for Ankara region simulation

heightmap_file: {os.path.basename(heightmap_path)}
size: 2000  # meters (2km x 2km)
min_elevation: {min_elevation:.2f}
max_elevation: {max_elevation:.2f}
origin_lat: 39.9334
origin_lon: 32.8597

# Heightmap details
width: 1024
height: 1024
sampling: 1  # sample every 1 pixel

# This represents approximately 2km x 2km area
# Each pixel = ~1.95 meters
"""
    
    metadata_path = heightmap_path.replace('.png', '.txt')
    with open(metadata_path, 'w') as f:
        f.write(metadata)
    
    print(f"Metadata saved to: {metadata_path}")

if __name__ == '__main__':
    # Get script directory
    script_dir = os.path.dirname(os.path.abspath(__file__))
    ws_dir = os.path.dirname(script_dir)
    terrain_dir = os.path.join(ws_dir, 'worlds', 'terrain')
    model_terrain_dir = os.path.join(ws_dir, 'worlds', 'models', 'terrain')
    
    # Create terrain directories if they don't exist
    os.makedirs(terrain_dir, exist_ok=True)
    os.makedirs(model_terrain_dir, exist_ok=True)
    
    # Generate heightmap
    output_path = os.path.join(terrain_dir, 'ankara_terrain.png')
    min_elev, max_elev = generate_terrain_heightmap(1024, 1024, output_path)
    
    # Copy to model directory for Gazebo
    import shutil
    model_heightmap_path = os.path.join(model_terrain_dir, 'ankara_terrain.png')
    shutil.copy2(output_path, model_heightmap_path)
    
    # Generate metadata
    generate_terrain_metadata(output_path, min_elev, max_elev)
    
    print("\n✓ Terrain generation complete!")
    print(f"  Heightmap created in:")
    print(f"    - worlds/terrain/ankara_terrain.png")
    print(f"    - worlds/models/terrain/ankara_terrain.png (Gazebo model)")
    print(f"  The terrain is ready to use in Gazebo simulation")
    print(f"  Launch with: ros2 launch terrain_simulation.launch.py")
