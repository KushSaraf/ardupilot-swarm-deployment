# Swarm Deployment & Launch

This directory contains `start_swarm.sh`, the primary master execution shell script to boot up a headless fleet of ArduPilot SITL instances and load the Gazebo Harmonic physics engine.

## `start_swarm.sh` Operation Flow

1. **Clean Process Tree:** It aggressively hunts down and neutralizes any zombie `sim_vehicle.py` or Gazebo daemons from previous crashes to guarantee pristine UDP/TCP port bindings.
2. **Boot Autopilots (Headless):** It assigns ports `14550` through `14580` to four distinct headless SITL copters, routing their SYSID configurations dynamically.
3. **Boot Physics:** It launches Gazebo Harmonic loaded with `iris_runway_swarm.sdf`, initializing the models to bridge natively with the ArduPilot instances.

## Usage

You must run this script strictly *before* triggering the python coordination logic:

```bash
chmod +x start_swarm.sh
./start_swarm.sh
```

Wait until Gazebo successfully opens before running your matrix sweep logic (e.g. `python3 ../scripts/swarm_controlv2.py 10 10 -10 -10`).
