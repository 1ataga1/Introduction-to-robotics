# DD2410 – Introduction to Robotics (KTH, 2025)

This repository contains coursework for **DD2410: Introduction to Robotics** at KTH (2025 edition).
It is organized by assignment, with material ranging from ROS 2 navigation and kinematics to planning and mapping.

## Repository Overview

- `assignment1/` — ROS 2 exploration and navigation (TurtleBot-style setup, launch files, RViz, maps, URDF)
- `assignment2_kinematics/` — kinematics package (SCARA/KUKA-related nodes, trajectories, paths, URDF)
- `assignment3_planning/` — path planning assignment (Dubins car, obstacle scenarios, standalone Python)
- `assignment4_mapping/` — mapping assignment (ROS 2 mapping engine, rosbag stages, reference maps)
- `assignment5/` — additional ROS 2 assignment packages (`irob_assignment_5`, `irob_interfaces`)

## Assignment Notes

### Assignment 1 — Exploration & Navigation

Contains a ROS 2 Python package (`irob_assignment_1`) with:
- launch files for simulator/navigation/SLAM workflows,
- RViz configuration,
- robot and world descriptions,
- exploration logic.

### Assignment 2 — Kinematics

Contains the `kinematics_assignment` package with:
- forward/inverse kinematics-related code,
- trajectory/path publishers,
- launch files for different robot setups,
- URDF and visualization resources.

### Assignment 3 — Planning (Dubins Car)

Standalone Python assignment focused on trajectory planning for a Dubins car under obstacle constraints.
Main files include:
- `solution.py`
- `main.py`
- `dubins.py`
- scenario JSON files and optional notebook/demo materials.

### Assignment 4 — Mapping

Contains `mapping_assignment` with staged bag files, scripts, launch files, and reference maps for map-building tasks.

### Assignment 5

Contains ROS 2 packages under `assignment5/src/`:
- `irob_assignment_5`
- `irob_interfaces`

## License & Academic Use

This repository is intended for educational use in DD2410 coursework.
Before publishing solutions publicly, verify course and KTH policies regarding assignment sharing.
