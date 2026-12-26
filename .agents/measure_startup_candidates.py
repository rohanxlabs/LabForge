#!/usr/bin/env python3
"""
Physics-active measurement of candidate startup poses.
Tests joint2 angles: 0, -15, -20, -30, -45, -60, -90 degrees.
"""
import sys
import numpy as np
from pathlib import Path

# Add src to path
sys.path.insert(0, str(Path(__file__).parent.parent / "src"))

def floats(seq):
    return [float(x) for x in seq]

def test_candidate(sim, scene_path, joint2_deg, num_steps=20):
    """
    Test a candidate startup pose with physics-active collision detection.
    
    Returns: dict with clearances, collisions, joint drift
    """
    print(f"\n{'='*80}")
    print(f"CANDIDATE: Joint2 = {joint2_deg} deg, all others = 0 deg")
    print(f"{'='*80}")
    
    scene = sim.scene
    
    # Reload scene fresh
    print(f"Loading scene: {scene_path}")
    sim.app.loadScene(str(scene_path))
    
    # Get joint objects
    joint_paths = [
        '/UR5/joint',
        '/UR5/joint/link/joint',
        '/UR5/joint/link/joint/link/joint',
        '/UR5/joint/link/joint/link/joint/link/joint',
        '/UR5/joint/link/joint/link/joint/link/joint/link/joint',
        '/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint',
    ]
    joints = [scene.getObject(p) for p in joint_paths]
    
    # Set candidate pose
    joint_angles = [0.0, np.radians(joint2_deg), 0.0, 0.0, 0.0, 0.0]
    for joint, angle in zip(joints, joint_angles):
        joint.joint.position = angle
    
    print(f"Set joints to: {[np.degrees(a) for a in joint_angles]} deg")
    
    # Get UR5 link shapes and RG2 shapes
    ur5_link_paths = [
        '/UR5/link_respondable',
        '/UR5/joint/link/link1_visible',
        '/UR5/joint/link/joint/link/link2_visible',
        '/UR5/joint/link/joint/link/link3_visible',
        '/UR5/joint/link/joint/link/joint/link/link4_visible',
        '/UR5/joint/link/joint/link/joint/link/joint/link/link5_visible',
        '/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/link6_visible',
        '/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint/link/link7_visible',
    ]
    
    rg2_link_paths = [
        '/RG2/RG2_openCloseJoint/link_respondable',
        '/RG2/RG2_openCloseJoint/link_respondable/RG2_attachPoint',
    ]
    
    ur5_shapes = []
    for path in ur5_link_paths:
        try:
            obj = scene.getObject(path)
            ur5_shapes.append((path, obj))
        except:
            pass  # Some links may not exist
    
    rg2_shapes = []
    for path in rg2_link_paths:
        try:
            obj = scene.getObject(path)
            rg2_shapes.append((path, obj))
        except:
            pass
    
    table = scene.getObject('/Table')
    table_handle = table.getHandle()
    table_pose = floats(table.getPose())
    table_bbox = floats(table.getBoundingBoxSize())
    table_max_z = table_pose[2] + table_bbox[2] / 2
    
    print(f"\nTable top Z: {table_max_z:.6f} m ({table_max_z * 1000:.3f} mm)")
    print(f"UR5 shapes to check: {len(ur5_shapes)}")
    print(f"RG2 shapes to check: {len(rg2_shapes)}")
    
    # Measure static clearances (before simulation)
    print(f"\n--- Static Clearances (before simulation) ---")
    min_static_clearance = float('inf')
    min_clearance_link = None
    
    for path, shape_obj in ur5_shapes:
        try:
            pose = floats(shape_obj.getPose())
            bbox = floats(shape_obj.getBoundingBoxSize())
            min_z = pose[2] - bbox[2] / 2
            clearance_mm = (min_z - table_max_z) * 1000
            
            link_name = path.split('/')[-1]
            print(f"  {link_name:30s}: min_z={min_z:.6f}m, clearance={clearance_mm:7.3f}mm")
            
            if clearance_mm < min_static_clearance:
                min_static_clearance = clearance_mm
                min_clearance_link = link_name
        except Exception as e:
            print(f"  {path}: ERROR - {e}")
    
    print(f"\nMinimum static clearance: {min_static_clearance:.3f} mm ({min_clearance_link})")
    
    # Start simulation
    print(f"\n--- Starting Physics Simulation ---")
    sim.scene.simulation.start()
    
    # Hold pose and step through physics
    recorded_joints = []
    collision_events = []
    min_dynamic_clearance = float('inf')
    
    for step in range(1, num_steps + 1):
        # Command joints to hold position
        for joint, angle in zip(joints, joint_angles):
            joint.joint.position = angle
        
        # Step physics
        sim.step()
        
        # Measure current joint positions
        current_joints = np.array([float(j.joint.position) for j in joints])
        recorded_joints.append(current_joints.copy())
        
        # Check collisions for UR5 shapes
        for path, shape_obj in ur5_shapes:
            handle = shape_obj.getHandle()
            result = sim.checkCollision(handle, table_handle)
            if result:
                collision_events.append((step, path, handle, table_handle))
        
        # Check collisions for RG2 shapes
        for path, shape_obj in rg2_shapes:
            handle = shape_obj.getHandle()
            result = sim.checkCollision(handle, table_handle)
            if result:
                collision_events.append((step, path, handle, table_handle))
        
        # Measure current clearances
        for path, shape_obj in ur5_shapes:
            try:
                pose = floats(shape_obj.getPose())
                bbox = floats(shape_obj.getBoundingBoxSize())
                min_z = pose[2] - bbox[2] / 2
                clearance_mm = (min_z - table_max_z) * 1000
                min_dynamic_clearance = min(min_dynamic_clearance, clearance_mm)
            except:
                pass
    
    # Stop simulation
    sim.scene.simulation.stop()
    
    # Wait for simulation to fully stop
    while sim.scene.simulation.state != sim.simulation_stopped:
        sim.step(wait=True)
    
    print(f"Physics simulation complete ({num_steps} steps)")
    
    # Analyze joint drift
    recorded_joints = np.array(recorded_joints)
    commanded = np.array(joint_angles)
    max_drift_per_joint = np.max(np.abs(recorded_joints - commanded), axis=0)
    max_drift_overall = float(np.max(max_drift_per_joint))
    
    print(f"\n--- Joint Drift Analysis ---")
    print(f"Commanded angles (deg): {[np.degrees(a) for a in joint_angles]}")
    print(f"Max drift per joint (deg): {[np.degrees(d) for d in max_drift_per_joint]}")
    print(f"Max drift overall: {np.degrees(max_drift_overall):.6f} deg")
    
    print(f"\n--- Collision Results ---")
    if collision_events:
        print(f"[X] COLLISIONS DETECTED: {len(collision_events)} events")
        for step, path, handle, table_h in collision_events[:10]:  # Show first 10
            link_name = path.split('/')[-1]
            print(f"  Step {step:2d}: {link_name} [handle {handle}] / Table [{table_h}]")
        if len(collision_events) > 10:
            print(f"  ... and {len(collision_events) - 10} more")
    else:
        print(f"[OK] NO COLLISIONS over {num_steps} steps")
    
    print(f"\n--- Dynamic Clearance ---")
    print(f"Minimum clearance during simulation: {min_dynamic_clearance:.3f} mm")
    
    # Summary
    has_collision = len(collision_events) > 0
    clearance_after_margin = min_dynamic_clearance - 2.0  # 2mm collision margin
    
    print(f"\n--- Summary ---")
    print(f"Joint2 angle: {joint2_deg}°")
    print(f"Min geometric clearance: {min_dynamic_clearance:.3f} mm")
    print(f"Clearance after 2mm margin: {clearance_after_margin:.3f} mm")
    print(f"Collision events: {len(collision_events)}")
    print(f"Max joint drift: {np.degrees(max_drift_overall):.6f} deg")
    print(f"Status: {'[X] FAIL' if has_collision or clearance_after_margin < 10.0 else '[OK] SAFE'}")
    
    return {
        'joint2_deg': joint2_deg,
        'min_clearance_mm': min_dynamic_clearance,
        'clearance_after_margin_mm': clearance_after_margin,
        'collision_count': len(collision_events),
        'collision_events': collision_events,
        'max_drift_deg': np.degrees(max_drift_overall),
        'is_safe': (not has_collision) and (clearance_after_margin >= 10.0)
    }

def main():
    # Import and setup
    import sim as sim_module
    from sim.zmqremoteapi import ZMQRemoteAPI
    
    # Configuration
    scene_path = Path(__file__).parent.parent / "simulation" / "scenes" / "LabForge.ttt"
    candidates = [0, -15, -20, -30, -45, -60, -90]
    
    print("="*80)
    print("PHYSICS-ACTIVE STARTUP POSE MEASUREMENT")
    print("="*80)
    print(f"Scene: {scene_path}")
    print(f"Candidates (joint2): {candidates} degrees")
    print(f"Steps per candidate: 20")
    print(f"Requirement: >= 12mm clearance (10mm net after 2mm margin), zero collisions")
    print("="*80)
    
    # Connect to CoppeliaSim
    try:
        print("\nConnecting to CoppeliaSim on 127.0.0.1:24020...")
        client = ZMQRemoteAPI(host='127.0.0.1', broker_port=24020)
        sim_module.Object._callMethod = client.call
        sim = sim_module
        print("Connected successfully")
    except Exception as e:
        print(f"[X] FAILED to connect to CoppeliaSim: {e}")
        print("Ensure CoppeliaSim is running with ZeroMQ Remote API on port 24020")
        return 1
    
    # Test each candidate
    results = []
    for candidate_deg in candidates:
        try:
            result = test_candidate(sim, scene_path, candidate_deg, num_steps=20)
            results.append(result)
        except Exception as e:
            print(f"\n[X] ERROR testing candidate {candidate_deg} deg: {e}")
            import traceback
            traceback.print_exc()
            results.append({
                'joint2_deg': candidate_deg,
                'min_clearance_mm': float('nan'),
                'clearance_after_margin_mm': float('nan'),
                'collision_count': -1,
                'collision_events': [],
                'max_drift_deg': float('nan'),
                'is_safe': False
            })
    
    # Summary table
    print("\n" + "="*80)
    print("MEASUREMENT SUMMARY")
    print("="*80)
    print(f"\n{'Joint2 (deg)':<15} {'Min Clearance':<18} {'After 2mm Margin':<18} {'Collisions':<12} {'Max Drift (deg)':<18} {'Status'}")
    print(f"{'-'*15} {'-'*18} {'-'*18} {'-'*12} {'-'*18} {'-'*10}")
    
    for r in results:
        collision_str = str(r['collision_count']) if r['collision_count'] >= 0 else "ERROR"
        status = "[OK] SAFE" if r['is_safe'] else "[X] FAIL"
        print(f"{r['joint2_deg']:<15} {r['min_clearance_mm']:<18.3f} {r['clearance_after_margin_mm']:<18.3f} {collision_str:<12} {r['max_drift_deg']:<18.6f} {status}")
    
    # Recommendation
    print("\n" + "="*80)
    print("RECOMMENDATION")
    print("="*80)
    
    safe_configs = [r for r in results if r['is_safe']]
    
    if not safe_configs:
        print("\n[X] NO SAFE CONFIGURATION FOUND")
        print("All tested angles either have <12mm clearance or trigger collisions.")
        print("\nREQUIRED: Adjust table height, base position, or test additional angles.")
        return 1
    
    # Choose smallest |angle|
    best = min(safe_configs, key=lambda x: abs(x['joint2_deg']))
    
    print(f"\n[OK] RECOMMENDED STARTUP CONFIGURATION:")
    print(f"   Joint angles (degrees): [0, {best['joint2_deg']}, 0, 0, 0, 0]")
    print(f"   Joint angles (radians): [0.0, {np.radians(best['joint2_deg']):.6f}, 0.0, 0.0, 0.0, 0.0]")
    print(f"   Measured clearance: {best['min_clearance_mm']:.3f} mm")
    print(f"   Net clearance (after 2mm margin): {best['clearance_after_margin_mm']:.3f} mm")
    print(f"   Collision-free over 20 physics steps: YES")
    print(f"   Max joint drift: {best['max_drift_deg']:.6f} deg")
    print(f"\n   Rationale: Smallest |joint2 angle| that provides >= 12mm clearance")
    print(f"              with zero collisions during physics-active hold test.")
    
    print("\n" + "="*80)
    print("MEASUREMENT COMPLETE")
    print("="*80)
    
    return 0

if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\n\nInterrupted by user")
        sys.exit(1)
    except Exception as e:
        print(f"\n\n[X] FATAL ERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
