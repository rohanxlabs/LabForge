from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[1]

def load_yaml(relative_path: str):
    path = ROOT / relative_path
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)

def main():
    project = load_yaml("config/project.yaml")
    workspace = load_yaml("config/workspace.yaml")
    tube = load_yaml("config/test_tube.yaml")
    assert project["project"]["name"] == "LabForge"
    assert workspace["units"] == "metres"
    assert tube["units"] == "metres"
    assert tube["test_tube"]["length"] > 0
    assert tube["test_tube"]["outer_diameter"] > 0
    print("Configuration files loaded successfully.")
    print("Robot model:", project["development"]["robot_model"])
    print("Reminder: workspace and tube dimensions are provisional.")

if __name__ == "__main__":
    main()
