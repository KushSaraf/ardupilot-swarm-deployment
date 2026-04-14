# Automated & Manual Environment Installation

This directory contains `basic_setup.sh`, a fully automated bash script that bootstraps a completely fresh Ubuntu installation into a production-ready ArduPilot SITL, ROS 2, and Gazebo Harmonic ecosystem. 

## 🚀 Option 1: Automated Install (Recommended)

Simply run the script with standard user permissions (you will be prompted for your `sudo` password):

```bash
chmod +x basic_setup.sh
./basic_setup.sh
```

> [!WARNING]
> Building the ArduPilot SITL firmwares natively via `./waf copter` can take 5 to 15 minutes depending on your CPU. Do not close the terminal during this step.

After completion, run `source ~/.bashrc`.

---

## 🛠️ Option 2: Manual Installation (Step-by-Step)

If the automated script fails or you prefer to install dependencies incrementally, follow these manual steps to replicate the environment setup exactly.

### 1. Create UAV Workspace
All tools and source code go inside this workspace.
```bash
mkdir -p ~/uav_ws/src
cd ~/uav_ws
```

### 2. System Preparation
Update and upgrade Ubuntu, then install essential build tools.
```bash
sudo apt update 
sudo apt upgrade -y 
sudo apt install -y build-essential cmake git wget curl
```

### 3. Install ROS 2 Humble
Set the locale to UTF-8:
```bash
sudo apt install locales -y
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

Add the ROS 2 apt repository and keys:
```bash
sudo apt install software-properties-common -y
sudo add-apt-repository universe -y
sudo apt install -y curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
```

Install ROS 2 tools and add them to your bashrc:
```bash
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc 
source ~/.bashrc
```

### 4. Install Gazebo Harmonic
ROS 2 Humble requires Gazebo Harmonic (`gz-harmonic`) as its simulated ecosystem.
```bash
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install -y gz-harmonic
```

### 5. Install ArduPilot + ArduPilot Gazebo Plugin
Clone the required repositories (including `ardupilot`, `ardupilot_gazebo`, `ardupilot_gz`):
```bash
cd ~/uav_ws
vcs import --input https://raw.githubusercontent.com/ArduPilot/ardupilot_gz/main/ros2_gz.repos --recursive src
```

Add Gazebo sources to `rosdep` to manage dependencies for the non-default pairing of ROS 2 Humble and Gazebo Harmonic:
```bash
sudo rosdep init
rosdep update
sudo wget https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list -O /etc/ros/rosdep/sources.list.d/00-gazebo.list
rosdep update
sudo apt update
rosdep install --from-paths src --ignore-src -y
```

### 6. Install Micro-XRCE-DDS-Gen & Build Ardupilot
```bash
sudo apt install default-jre -y
cd ~/uav_ws
git clone --recurse-submodules https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git
cd Micro-XRCE-DDS-Gen
./gradlew assemble
echo "export PATH=\$PATH:$PWD/scripts" >> ~/.bashrc
```

Install prerequisites and build SITL (this takes time):
```bash
cd ~/uav_ws/src/ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y
# Do not forget to reload your bash or open a new terminal after this script!
./waf configure --board sitl 
./waf copter 
```

### 7. Configure Environment Variables
You must inject these variables to ensure Gazebo finds the ArduPilot plugins and models.
```bash
echo 'export GZ_VERSION=harmonic' >> ~/.bashrc
echo 'export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/uav_ws/install/ardupilot_gazebo/lib:$HOME/uav_ws/build/ardupilot_gazebo:${GZ_SIM_SYSTEM_PLUGIN_PATH}' >> ~/.bashrc
echo 'export GZ_SIM_RESOURCE_PATH=$HOME/uav_ws/src:$HOME/uav_ws/src/ardupilot_gazebo:${GZ_SIM_RESOURCE_PATH}' >> ~/.bashrc
echo 'export GZ_SIM_RESOURCE_PATH=$HOME/uav_ws/src/ardupilot_gazebo/models:$HOME/uav_ws/src/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH}' >> ~/.bashrc
echo 'source "$HOME/uav_ws/src/ardupilot/Tools/completion/completion.bash" ' >> ~/.bashrc
echo 'export PATH=$PATH:$HOME/uav_ws/src/ardupilot/Tools/autotest' >> ~/.bashrc
echo 'export PATH="$HOME/.local/bin:$PATH"' >> ~/.bashrc
source ~/.bashrc
```

### 8. Python APIs & QGroundControl Configuration
Install the Python autopilot connection packages:
```bash
pip3 install MAVProxy dronekit --user
```

Enable serial-port background access (removes modem blocks) for QGroundControl:
```bash
sudo usermod -aG dialout "$(id -un)"
sudo apt install gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl -y
sudo apt install libfuse2 -y
sudo apt install libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor-dev -y
```

Finally, fetch QGroundControl:
```bash
cd ~
wget https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl-x86_64.AppImage
chmod +x QGroundControl-x86_64.AppImage
```

You are now fully configured and can launch the swarm setup!

---

## ✅ Testing Your Installation

Once you have completed either the automated or manual setup, restart your terminal and follow these steps to verify that ArduPilot and Gazebo have successfully bridged.

### 1. Test ArduPilot SITL Alone
Ensure the simulated flight computer runs independently:
```bash
cd ~/uav_ws/src/ardupilot/ArduCopter 
sim_vehicle.py -v ArduCopter -f gazebo-iris --console --map
```
*If a console opens and initializes, the SITL backend is fully functional.*

### 2. Test SITL + Gazebo Connection (Full Pipeline)
To ensure the UDP/TCP bridging and physics models are working correctly, open **three separate terminals**:

**Terminal 1 (ArduPilot):**
```bash
cd ~/uav_ws/src/ardupilot/ArduCopter 
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map
```

**Terminal 2 (Gazebo):**
```bash
gz sim -v4 -r ~/uav_ws/src/ardupilot_gazebo/worlds/iris_runway.sdf
```
*Note: Wait until you see `ArduPilot Ready TCP connection established`.*

**Terminal 3 (QGroundControl):**
```bash
cd ~
./QGroundControl-x86_64.AppImage
```
*QGroundControl should automatically detect the SITL drone and allow you to view telemetry or arm the drone locally.*
