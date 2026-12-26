#!/usr/bin/env python3
"""
Offline test for Stage 0.3 CLI argument parsing.
Tests --measure-startup-clearance and --compare-scene validation.
"""

import sys
from pathlib import Path

# Add src to path
sys.path.insert(0, str(Path(__file__).parent / "src"))

# Import only the parse_args function (avoid import errors from other modules)
import argparse
from pick_and_place import parse_args


def test_measure_startup_clearance_flag():
    """Test that --measure-startup-clearance flag is accepted"""
    args = parse_args(["--measure-startup-clearance"])
    assert args.measure_startup_clearance is True
    print("✓ --measure-startup-clearance flag accepted")


def test_compare_scene_requires_measure():
    """Test that --compare-scene requires --measure-startup-clearance"""
    try:
        args = parse_args(["--compare-scene", "scene.ttt"])
        print("✗ --compare-scene without --measure-startup-clearance should fail")
        sys.exit(1)
    except SystemExit as e:
        # argparse.error() calls sys.exit(2)
        if e.code == 2:
            print("✓ --compare-scene correctly requires --measure-startup-clearance")
        else:
            raise


def test_compare_scene_with_measure():
    """Test that --compare-scene works with --measure-startup-clearance"""
    args = parse_args([
        "--measure-startup-clearance",
        "--compare-scene", "simulation/scenes/test.ttt"
    ])
    assert args.measure_startup_clearance is True
    assert args.compare_scene == Path("simulation/scenes/test.ttt")
    print("✓ --compare-scene works with --measure-startup-clearance")


def test_scene_file_override():
    """Test that --scene-file can be combined with clearance mode"""
    args = parse_args([
        "--measure-startup-clearance",
        "--scene-file", "custom/scene.ttt"
    ])
    assert args.measure_startup_clearance is True
    assert args.scene_file == Path("custom/scene.ttt")
    print("✓ --scene-file works with --measure-startup-clearance")


if __name__ == "__main__":
    print("Testing Stage 0.3 CLI argument parsing...")
    print()
    
    try:
        test_measure_startup_clearance_flag()
        test_compare_scene_requires_measure()
        test_compare_scene_with_measure()
        test_scene_file_override()
        print()
        print("All argument parsing tests passed!")
        sys.exit(0)
    except Exception as e:
        print(f"\n✗ Test failed: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
