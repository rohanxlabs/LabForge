"""Validate all project configuration files without connecting to CoppeliaSim."""

from .configuration import load_configuration


def main():
    configuration = load_configuration()
    project = configuration["project"]
    development = project["development"]
    print("Configuration files loaded and validated successfully.")
    print("Robot model:", development["robot_model"])
    print("Scene:", development["scene_name"], "->", development["scene_file"])
    print("Reminder: robot, workspace, tube, and task values remain provisional.")


if __name__ == "__main__":
    main()
