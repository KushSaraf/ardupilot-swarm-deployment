#!/bin/bash

# ArduPilot SITL, ROS2 Humble, & Gazebo Harmonic Setup Script
# Based on the custom UAV Environment setup documentation.

set -e # Exit immediately if a command fails

echo "============================================================"
echo "    Starting UAV Environment Automated Installation         "
echo "============================================================"

# --- 1. Create UAV Workspace ---
echo "[1/10] Creating UAV Workspace..."
mkdir -p ~/uav_ws/src

# --- 2. System Preparation ---
echo "[2/10] Updating and Upgrading System..."
sudo apt update
sudo apt upgrade -y
sudo apt install -y build-essential cmake git wget curl

# --- 3. Install ROS2 Humble ---
echo "[3/10] Installing ROS2 Humble..."
# Locales
sudo apt install locales -y
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Repository Setup
sudo apt install software-properties-common -y
sudo add-apt-repository universe -y
sudo apt install -y curl gnupg lsb-release

# Add ROS Keys
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools

# Source ROS2 automatically
if ! grep -q "/opt/ros/humble/setup.bash" ~/.bashrc; then
    echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
fi

# --- 4. Install Gazebo Harmonic ---
echo "[4/10] Installing Gazebo Harmonic..."
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install -y gz-harmonic

# --- 5. Install ArduPilot + Plugin ---
echo "[5/10] Installing ArduPilot & Gazebo Plugins..."
cd ~/uav_ws
vcs import --input https://raw.githubusercontent.com/ArduPilot/ardupilot_gz/main/ros2_gz.repos --recursive src

# Gazebo to ROSDEP for Harmonic mismatch
sudo rosdep init || true
rosdep update
sudo wget https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list -O /etc/ros/rosdep/sources.list.d/00-gazebo.list
rosdep update

source /opt/ros/humble/setup.bash
sudo apt update
rosdep install --from-paths src --ignore-src -y

# Installing MicroXRCEDDSGen
sudo apt install default-jre -y
cd ~/uav_ws
if [ ! -d "Micro-XRCE-DDS-Gen" ]; then
    git clone --recurse-submodules https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git
    cd Micro-XRCE-DDS-Gen
    ./gradlew assemble
    echo "export PATH=\$PATH:$PWD/scripts" >> ~/.bashrc
fi

# Install ArduPilot Prerequisites
echo "[6/10] Installing ArduPilot Prerequisites..."
cd ~/uav_ws/src/ardupilot
USER_NAME="$(id -un)"
Tools/environment_install/install-prereqs-ubuntu.sh -y

# Compile ArduPilot
echo "[7/10] Building ArduPilot SITL (This will take a few minutes)..."
cd ~/uav_ws/src/ardupilot
./waf configure --board sitl
./waf copter

# Compile ROS2 Workspace
echo "[8/10] Building ROS2 Workspace..."
cd ~/uav_ws
colcon build

# --- 6. Configure Environment Variables ---
echo "[9/10] Configuring Environment Variables..."
if ! grep -q "GZ_SIM_SYSTEM_PLUGIN_PATH" ~/.bashrc; then
    echo 'export GZ_VERSION=harmonic' >> ~/.bashrc
    echo 'export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/uav_ws/install/ardupilot_gazebo/lib:$HOME/uav_ws/build/ardupilot_gazebo:${GZ_SIM_SYSTEM_PLUGIN_PATH}' >> ~/.bashrc
    echo 'export GZ_SIM_RESOURCE_PATH=$HOME/uav_ws/src:$HOME/uav_ws/src/ardupilot_gazebo:${GZ_SIM_RESOURCE_PATH}' >> ~/.bashrc
    echo 'export GZ_SIM_RESOURCE_PATH=$HOME/uav_ws/src/ardupilot_gazebo/models:$HOME/uav_ws/src/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH}' >> ~/.bashrc
    echo "source \"/home/$USER_NAME/uav_ws/src/ardupilot/Tools/completion/completion.bash\" " >> ~/.bashrc
    echo 'export PATH=$PATH:$HOME/uav_ws/src/ardupilot/Tools/autotest' >> ~/.bashrc
    echo 'export PATH="$HOME/.local/bin:$PATH"' >> ~/.bashrc
fi

# --- 7. Install Python Tools & QGroundControl ---
echo "[10/10] Installing MAVProxy, DroneKit & QGroundControl..."
pip3 install MAVProxy dronekit --user

# Serial Port Access
sudo usermod -aG dialout "$USER_NAME"

sudo apt install gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl -y
sudo apt install libfuse2 -y
sudo apt install libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor-dev -y

cd ~
if [ ! -f "QGroundControl-x86_64.AppImage" ]; then
    wget https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl-x86_64.AppImage
    chmod +x QGroundControl-x86_64.AppImage
fi

echo "============================================================"
echo " Installation Complete! "
echo " Please close this terminal and open a new one logic apply changes."
echo "============================================================"
