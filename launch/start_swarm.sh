#!/bin/bash

# Kill previous zombies properly using pkill and fuser to prevent 'Address already in use'
pkill -9 -f sim_vehicle.py
pkill -9 -f arducopter
pkill -9 -f mavproxy
pkill -9 -f "gz sim"

# Write unique SYSID param files for each drone
echo "SYSID_THISMAV 1" > /tmp/drone1.parm
echo "SYSID_THISMAV 2" > /tmp/drone2.parm
echo "SYSID_THISMAV 3" > /tmp/drone3.parm
echo "SYSID_THISMAV 4" > /tmp/drone4.parm

# Force clear the networking ports
fuser -k -9 5760/tcp 5770/tcp 5780/tcp 5790/tcp 2>/dev/null
fuser -k -9 14550/udp 14560/udp 14570/udp 14580/udp 2>/dev/null
fuser -k -9 9002/udp 9012/udp 9022/udp 9032/udp 2>/dev/null

# Brief pause to let ports fully release
sleep 2

echo "Starting 4 ArduPilot SITL instances in the background..."

DISPLAY="" nohup sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I 0 -N \
  --out 127.0.0.1:14550 \
  --add-param-file=/tmp/drone1.parm \
  --mavproxy-args="--daemon" > drone1.log 2>&1 &
echo "Drone 1 SITL launched (Port 14550)"
sleep 2

DISPLAY="" nohup sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I 1 -N \
  --out 127.0.0.1:14560 \
  --add-param-file=/tmp/drone2.parm \
  --mavproxy-args="--daemon" > drone2.log 2>&1 &
echo "Drone 2 SITL launched (Port 14560)"
sleep 2

DISPLAY="" nohup sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I 2 -N \
  --out 127.0.0.1:14570 \
  --add-param-file=/tmp/drone3.parm \
  --mavproxy-args="--daemon" > drone3.log 2>&1 &
echo "Drone 3 SITL launched (Port 14570)"
sleep 2

DISPLAY="" nohup sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I 3 -N \
  --out 127.0.0.1:14580 \
  --add-param-file=/tmp/drone4.parm \
  --mavproxy-args="--daemon" > drone4.log 2>&1 &
echo "Drone 4 SITL launched (Port 14580)"
sleep 3

# Verify all 4 are actually alive before proceeding
echo ""
echo "--- Verifying SITL processes are alive ---"
ALIVE=$(pgrep -c -f sim_vehicle.py)
if [ "$ALIVE" -lt 4 ]; then
  echo "ERROR: Only $ALIVE/4 SITL instances running! Check drone1.log etc."
  echo "Last 10 lines of drone1.log:"
  tail -10 drone1.log
  exit 1
fi
echo "All $ALIVE SITL instances confirmed running."

echo ""
echo "=========================================================="
echo "SITL Nodes Running! Now automatically starting Gazebo Unpaused..."
echo "=========================================================="
echo ""

# Export the local repository directory
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GZ_SIM_RESOURCE_PATH="$REPO_DIR/gazebo_assets/models:$REPO_DIR/gazebo_assets/worlds:${GZ_SIM_RESOURCE_PATH}"

# Run Gazebo automatically in the background, with -r (Run on start)
nohup gz sim "$REPO_DIR/gazebo_assets/worlds/iris_runway_swarm.sdf" -r > /tmp/gazebo.log 2>&1 &

echo "Gazebo GUI is starting..."
echo "Waiting 15 seconds for Gazebo to load physics..."
sleep 15

echo ""
echo "Simulation environment is fully online!"
echo "Now run the control script:"
echo "   python3 scripts/swarm_controlv2.py <x1> <y1> <x2> <y2>"