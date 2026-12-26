#!/usr/bin/env python3
"""
Measure exact scene geometry in stopped state.
Reports UR5 root, link1, link3, and Table poses and bounding boxes.
"""
import sys
from pathlib import Path

# Add src to path
sys.path.insert(0, str(Path(__file__).parent.parent / "src"))

def floats(seq):
    """Convert sequence to list of floats, handling tuples and nested arrays."""
    try:
        # Try direct iteration first
        return [float(x) for x in seq]
    except (TypeError, ValueError):
        # If that fails, it might already be a scalar or special type
        return list(seq) if hasattr(seq, '__iter__') else [float(seq)]

def main():
    import sim as sim_module
    from sim.zmqremoteapi import ZMQRemoteAPI
    
    scene_path = Path(__file__).parent.parent / "simulation" / "scenes" / "LabForge.ttt"
    
    print("="*80)
    print("SCENE GEOMETRY MEASUREMENT (STOPPED STATE)")
    print("="*80)
    print(f"Scene: {scene_path}\n")
    
    # Connect
    try:
        client = ZMQRemoteAPI(host='127.0.0.1', broker_port=24020)
        sim_module.Object._callMethod = client.call
        sim = sim_module
    except Exception as e:
        print(f"ERROR connecting: {e}")
        return 1
    
    # Load scene
    print(f"Loading scene...")
    sim.app.loadScene(str(scene_path))
    print(f"Scene loaded (simulation stopped)\n")
    
    # Get objects
    scene = sim.scene
    ur5_root = scene.getObject('/UR5')
    link1 = scene.getObject('/UR5/link1_visible')
    link3 = scene.getObject('/UR5/joint/link/joint/link/link3_visible')
    table = scene.getObject('/Table')
    
    # Try to get floor
    try:
        floor = scene.getObject('/Floor')
        has_floor = True
    except:
        has_floor = False
    
    print("="*80)
    print("UR5 ROOT")
    print("="*80)
    ur5_pose = floats(ur5_root.getPose())
    print(f"Path: /UR5")
    print(f"Pose (m): [{ur5_pose[0]:.6f}, {ur5_pose[1]:.6f}, {ur5_pose[2]:.6f}]")
    print(f"Pose Z: {ur5_pose[2]:.6f} m ({ur5_pose[2]*1000:.3f} mm)")
    
    print("\n" + "="*80)
    print("UR5 LINK1 (BASE LINK) - /UR5/link1_visible")
    print("="*80)
    link1_pose = floats(link1.getPose())
    link1_bbox_raw = link1.model.bbSize
    link1_bbox = [float(link1_bbox_raw[0]), float(link1_bbox_raw[1]), float(link1_bbox_raw[2])]
    link1_center_z = link1_pose[2]
    link1_min_z = link1_center_z - link1_bbox[2] / 2
    link1_max_z = link1_center_z + link1_bbox[2] / 2
    
    print(f"Pose (m): [{link1_pose[0]:.6f}, {link1_pose[1]:.6f}, {link1_pose[2]:.6f}]")
    print(f"Bbox size (m): [{link1_bbox[0]:.6f}, {link1_bbox[1]:.6f}, {link1_bbox[2]:.6f}]")
    print(f"Center Z: {link1_center_z:.6f} m ({link1_center_z*1000:.3f} mm)")
    print(f"Min Z (bottom): {link1_min_z:.6f} m ({link1_min_z*1000:.6f} mm)")
    print(f"Max Z (top): {link1_max_z:.6f} m ({link1_max_z*1000:.3f} mm)")
    
    print("\n" + "="*80)
    print("UR5 LINK3 - /UR5/joint/link/joint/link/link3_visible")
    print("="*80)
    link3_pose = floats(link3.getPose())
    link3_bbox_raw = link3.model.bbSize
    link3_bbox = [float(link3_bbox_raw[0]), float(link3_bbox_raw[1]), float(link3_bbox_raw[2])]
    link3_center_z = link3_pose[2]
    link3_min_z = link3_center_z - link3_bbox[2] / 2
    link3_max_z = link3_center_z + link3_bbox[2] / 2
    
    print(f"Pose (m): [{link3_pose[0]:.6f}, {link3_pose[1]:.6f}, {link3_pose[2]:.6f}]")
    print(f"Bbox size (m): [{link3_bbox[0]:.6f}, {link3_bbox[1]:.6f}, {link3_bbox[2]:.6f}]")
    print(f"Center Z: {link3_center_z:.6f} m ({link3_center_z*1000:.3f} mm)")
    print(f"Min Z (bottom): {link3_min_z:.6f} m ({link3_min_z*1000:.6f} mm)")
    print(f"Max Z (top): {link3_max_z:.6f} m ({link3_max_z*1000:.3f} mm)")
    
    print("\n" + "="*80)
    print("TABLE - /Table")
    print("="*80)
    table_pose = floats(table.getPose())
    table_bbox_raw = table.model.bbSize
    table_bbox = [float(table_bbox_raw[0]), float(table_bbox_raw[1]), float(table_bbox_raw[2])]
    table_center_z = table_pose[2]
    table_min_z = table_center_z - table_bbox[2] / 2
    table_max_z = table_center_z + table_bbox[2] / 2
    
    print(f"Pose (m): [{table_pose[0]:.6f}, {table_pose[1]:.6f}, {table_pose[2]:.6f}]")
    print(f"Bbox size (m): [radius={table_bbox[0]/2:.6f}, height={table_bbox[2]:.6f}]")
    print(f"Center Z: {table_center_z:.6f} m ({table_center_z*1000:.3f} mm)")
    print(f"Min Z (bottom): {table_min_z:.6f} m ({table_min_z*1000:.3f} mm)")
    print(f"Max Z (top/surface): {table_max_z:.6f} m ({table_max_z*1000:.3f} mm)")
    
    # Visual identification
    table_appearance = "white disc" if table_bbox[0] > 0.5 else "unknown"
    print(f"\nVisual identification: {table_appearance} (radius ~{table_bbox[0]/2:.2f}m)")
    
    if has_floor:
        print("\n" + "="*80)
        print("FLOOR (if present)")
        print("="*80)
        floor_pose = floats(floor.getPose())
        floor_bbox_raw = floor.model.bbSize
        floor_bbox = [float(floor_bbox_raw[0]), float(floor_bbox_raw[1]), float(floor_bbox_raw[2])]
        print(f"Path: /Floor")
        print(f"Pose (m): [{floor_pose[0]:.6f}, {floor_pose[1]:.6f}, {floor_pose[2]:.6f}]")
        print(f"Bbox size (m): [{floor_bbox[0]:.6f}, {floor_bbox[1]:.6f}, {floor_bbox[2]:.6f}]")
        print(f"Visual identification: checkered plane")
        print(f"\nNote: Floor is NOT the table. Table is the white disc at Z={table_max_z*1000:.3f}mm")
    
    print("\n" + "="*80)
    print("CLEARANCE ANALYSIS")
    print("="*80)
    link1_clearance_mm = (link1_min_z - table_max_z) * 1000
    link3_clearance_mm = (link3_min_z - table_max_z) * 1000
    
    print(f"Link1 (base) bottom to Table top:")
    print(f"  Link1 min Z: {link1_min_z*1000:.6f} mm")
    print(f"  Table top Z: {table_max_z*1000:.3f} mm")
    print(f"  Clearance: {link1_clearance_mm:.6f} mm")
    print(f"  Status: {'CONTACT' if abs(link1_clearance_mm) < 1.0 else 'GAP' if link1_clearance_mm > 0 else 'PENETRATION'}")
    
    print(f"\nLink3 bottom to Table top (at zero joints):")
    print(f"  Link3 min Z: {link3_min_z*1000:.6f} mm")
    print(f"  Table top Z: {table_max_z*1000:.3f} mm")
    print(f"  Clearance: {link3_clearance_mm:.6f} mm")
    print(f"  Status: {'SAFE' if link3_clearance_mm >= 10.0 else 'UNSAFE'}")
    
    print("\n" + "="*80)
    print("PLAN.MD VERIFICATION")
    print("="*80)
    print(f"Expected per PLAN.md §748:")
    print(f"  UR5 root Z: 0.785 m (785.000 mm)")
    print(f"  Table center: 0.785 + (-0.025) = 0.760 m (760.000 mm)")
    print(f"  Table height: 0.020 m (20.000 mm)")
    print(f"  Table top: 0.760 + 0.010 = 0.770 m (770.000 mm)")
    print(f"  Link1 bbox min: ~0.77035 m (770.350 mm)")
    print(f"  Expected clearance: ~0.350 mm")
    
    print(f"\nActual measured:")
    print(f"  UR5 root Z: {ur5_pose[2]:.6f} m ({ur5_pose[2]*1000:.3f} mm)")
    print(f"  Table center: {table_center_z:.6f} m ({table_center_z*1000:.3f} mm)")
    print(f"  Table top: {table_max_z:.6f} m ({table_max_z*1000:.3f} mm)")
    print(f"  Link1 bbox min: {link1_min_z:.6f} m ({link1_min_z*1000:.6f} mm)")
    print(f"  Measured clearance: {link1_clearance_mm:.6f} mm")
    
    discrepancy = abs(link1_clearance_mm - 0.350)
    if discrepancy < 0.1:
        print(f"\n[OK] Geometry matches PLAN.md within 0.1mm tolerance")
        print(f"  Discrepancy: {discrepancy:.6f} mm")
    else:
        print(f"\n[WARNING] Geometry differs from PLAN.md")
        print(f"  Discrepancy: {discrepancy:.6f} mm")
    
    print("\n" + "="*80)
    print("CONCLUSION")
    print("="*80)
    if abs(link1_clearance_mm) < 1.0:
        print("Robot base is IN CONTACT with table (clearance < 1mm)")
        print("There is NO floating gap. The robot is properly mounted.")
    elif link1_clearance_mm > 10:
        print(f"Robot base is {link1_clearance_mm:.1f}mm ABOVE table")
        print("Robot appears to be floating (investigate visual vs collision mesh)")
    else:
        print(f"Robot base has {link1_clearance_mm:.1f}mm clearance")
        print("Small gap may be collision margin or visual mesh offset")
    
    print("\n" + "="*80)
    
    return 0

if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\n\nInterrupted")
        sys.exit(1)
    except Exception as e:
        print(f"\n\nERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
