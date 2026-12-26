#!/usr/bin/env python3
"""Measure link3/table geometry with different joint configurations."""
import sys
import numpy as np
from coppeliasim_python import RemoteAPIClient

def floats(seq):
    return [float(x) for x in seq]

def measure_config(sim, scene, joints, config_name, joint_angles):
    """Set joint config and measure link3 bbox min Z."""
    print(f"\n=== {config_name} ===")
    print(f"Joint angles (deg): {[np.degrees(a) for a in joint_angles]}")
    
    # Set joint angles
    for joint, angle in zip(joints, joint_angles):
        joint.joint.position = angle
    
    # Get link3 and table objects
    link3 = scene.getObject('/UR5/joint/link/joint/link/link3_visible')
    table = scene.getObject('/Table')
    
    # Get bounding boxes
    link3_bbox = floats(link3.getBoundingBoxSize())
    link3_pose = floats(link3.getPose())
    link3_center_z = link3_pose[2]
    link3_min_z = link3_center_z - link3_bbox[2] / 2
    
    table_bbox = floats(table.getBoundingBoxSize())
    table_pose = floats(table.getPose())
    table_center_z = table_pose[2]
    table_max_z = table_center_z + table_bbox[2] / 2
    
    clearance = link3_min_z - table_max_z
    clearance_mm = clearance * 1000
    
    print(f"Link3 center Z: {link3_center_z:.6f} m")
    print(f"Link3 bbox Z: {link3_bbox[2]:.6f} m")
    print(f"Link3 min Z: {link3_min_z:.6f} m")
    print(f"Table center Z: {table_center_z:.6f} m")
    print(f"Table bbox Z: {table_bbox[2]:.6f} m")
    print(f"Table max Z (top): {table_max_z:.6f} m")
    print(f"Clearance: {clearance_mm:.3f} mm")
    
    return {
        'config': config_name,
        'joint_angles_rad': joint_angles,
        'joint_angles_deg': [np.degrees(a) for a in joint_angles],
        'link3_min_z': link3_min_z,
        'table_max_z': table_max_z,
        'clearance_mm': clearance_mm
    }

def main():
    client = RemoteAPIClient()
    sim = client.require('sim')
    
    # Load scene
    scene_path = r'E:\Projects\LabForge\simulation\scenes\LabForge.ttt'
    print(f"Loading scene: {scene_path}")
    scene = sim.loadScene(scene_path)
    
    # Get joints
    joint_paths = [
        '/UR5/joint',
        '/UR5/joint/link/joint',
        '/UR5/joint/link/joint/link/joint',
        '/UR5/joint/link/joint/link/joint/link/joint',
        '/UR5/joint/link/joint/link/joint/link/joint/link/joint',
        '/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint',
    ]
    joints = [scene.getObject(p) for p in joint_paths]
    
    # Test configurations
    configs = [
        ("Zero joints (all 0)", [0, 0, 0, 0, 0, 0]),
        ("Joint 1: +30°", [np.radians(30), 0, 0, 0, 0, 0]),
        ("Joint 2: -30° (elbow up)", [0, np.radians(-30), 0, 0, 0, 0]),
        ("Joint 2: -45° (elbow up)", [0, np.radians(-45), 0, 0, 0, 0]),
        ("Joint 2: -60° (elbow up)", [0, np.radians(-60), 0, 0, 0, 0]),
        ("Joint 2: -90° (elbow up)", [0, np.radians(-90), 0, 0, 0, 0]),
        ("Joint 3: +30°", [0, 0, np.radians(30), 0, 0, 0]),
        ("Joint 3: +45°", [0, 0, np.radians(45), 0, 0, 0]),
    ]
    
    results = []
    for config_name, angles in configs:
        try:
            result = measure_config(sim, scene, joints, config_name, angles)
            results.append(result)
        except Exception as e:
            print(f"ERROR measuring {config_name}: {e}")
    
    # Summary
    print("\n" + "="*60)
    print("SUMMARY")
    print("="*60)
    print(f"{'Config':<30} {'Clearance (mm)':>15} {'Safe?':>8}")
    print("-"*60)
    for r in results:
        safe = "✓" if r['clearance_mm'] >= 10.0 else "✗"
        print(f"{r['config']:<30} {r['clearance_mm']:>15.3f} {safe:>8}")
    
    # Recommended config
    print("\n" + "="*60)
    print("RECOMMENDED STARTUP CONFIG (>=10mm clearance):")
    print("="*60)
    safe_configs = [r for r in results if r['clearance_mm'] >= 10.0]
    if safe_configs:
        # Pick smallest joint movement
        best = min(safe_configs, key=lambda r: sum(abs(a) for a in r['joint_angles_rad']))
        print(f"Config: {best['config']}")
        print(f"Joints (rad): {best['joint_angles_rad']}")
        print(f"Joints (deg): {[f'{a:.1f}' for a in best['joint_angles_deg']]}")
        print(f"Clearance: {best['clearance_mm']:.3f} mm")
    else:
        print("NO SAFE CONFIG FOUND with >=10mm clearance!")
    
    client.stop()

if __name__ == '__main__':
    main()
