# ArduPilot Gazebo Swarm Deployment 🚁

This repository provides an automated, scalable framework to run a **Multi-Drone ArduPilot SITL Swarm** in the Gazebo Harmonic physics engine. It features dynamic coordinate mapping, collision-free geometry boundaries, and a natively interpolated Python execution engine to drive robust survey sweeps across massive drone arrays.

## Features
- **One-Click Installation:** Fully automates the compilation chain for ROS 2 Humble, Gazebo Harmonic, ArduPilot plugins, and `sim_vehicle.py` via `install/basic_setup.sh`.
- **4-Drone Headless Execution:** `start_swarm.sh` rapidly scaffolds multiple non-conflicting PyMavlink TCP/UDP connections for independent drone SYSIDs (Ports 14550–14580).
- **Geometric Bounding:** `swarm_controlv2.py` mathematically dissects Cartesian bounding boxes, issuing strictly collision-free boundary limits per drone.
- **Python Interpolator Engine:** Bypasses unpredictable Guided Mode kinematic boundaries with custom real-time line-tracing logic, resulting in 0% waypoint overshoot.

---

![Drones in the Gazebo World](images/img2.jpeg)

## 🛠️ Getting Started

### 1. Installation & Environment Setup
If you do not already have the entire ArduPilot and ROS 2 ecosystem installed and configured, this package includes an automated installer script.

Navigate to the `install` folder and [read the installation documentation](install/README.md).
```bash
cd install
chmod +x basic_setup.sh
./basic_setup.sh
```
*(After this completes, close and reopen your terminal or run `source ~/.bashrc` before moving on).*

---

### 2. Booting the Swarm
The deployment script is entirely self-reliant. It cleans your system of zombie UDP binds, spawns four headless SITL physics nodes with explicit `SYSID_THISMAV` IDs, and natively injects the local custom models directly into the Gazebo Physics Engine.

Navigate to the `launch` folder and [read the launch documentation](launch/README.md).
```bash
cd launch
chmod +x start_swarm.sh
./start_swarm.sh
```

---

### 3. Executing the Autonomous Survey
Once the physics engine visually boots and all drones are on the runway, you can trigger the matrix geometry coordinator.

Provide a Cartesian bounding box defined by diagonally opposed coordinates `(x1, y1)` and `(x2, y2)`. The script cleanly slices this box into quadrants.
```bash
cd scripts
python3 swarm_controlv2.py 10 10 -10 -10
```

*For more options related to waypoint radius, dwelling length, and crawl speed, use `python3 swarm_controlv2.py --help`.*

---

## Architecture Summary
> **Gazebo to MAVLink Origin Correction:**
> Gazebo natively drops the Iris drones on the runway with a heading rotated `90°` Counter-Clockwise (`+Y`). Since ArduPilot bootstraps assuming `Nose == North`, ArduCopter's True North is physically fixed to Gazebo's `-X` axes! Our scripts automatically account for this massive inversion matrix so you do not have to manually rotate UI layers!

## License 
Released under the MIT License. Feel free to fork, clone, map, and sweep!
