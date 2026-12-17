#!/usr/bin/env bash
# Automated ROS2 Humble + Unity ROS-TCP-Endpoint + MCT443s EKF Workspace Setup
# Target: Ubuntu 22.04 (Jammy) on WSL2

set -euo pipefail

echo "=== 1. Setting UTF-8 locale & enabling Ubuntu universe repo ==="
sudo apt-get update
sudo apt-get install -y locales software-properties-common curl gnupg lsb-release git
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository -y universe

echo "=== 2. Adding official ROS2 Humble apt repository ==="
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
    sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

echo "=== 3. Installing ROS2 Humble Desktop + colcon + OpenCV + numpy ==="
sudo apt-get update
sudo apt-get install -y \
    ros-humble-desktop \
    python3-colcon-common-extensions \
    python3-pip \
    python3-numpy \
    python3-opencv \
    ros-humble-cv-bridge

echo "=== 4. Configuring ~/.bashrc ==="
if ! grep -q "source /opt/ros/humble/setup.bash" ~/.bashrc; then
    echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
fi

echo "=== 5. Creating ~/mct443s_ws & cloning Unity ROS-TCP-Endpoint ==="
mkdir -p ~/mct443s_ws/src
cd ~/mct443s_ws/src
if [ ! -d "ROS-TCP-Endpoint" ]; then
    git clone -b main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git
fi

echo "=== 6. Building ROS-TCP-Endpoint with colcon ==="
cd ~/mct443s_ws
set +u
source /opt/ros/humble/setup.bash
set -u
colcon build --symlink-install

if ! grep -q "source ~/mct443s_ws/install/setup.bash" ~/.bashrc; then
    echo "source ~/mct443s_ws/install/setup.bash" >> ~/.bashrc
fi

echo "================================================================"
echo "ROS2 Humble + Unity ROS-TCP-Endpoint installed & built!"
echo "To start the Unity bridge (port 10050 avoids Grafana on port 10000):"
echo "  ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10050"
echo "To run the 6-State EKF node:"
echo "  python3 '/mnt/c/Users/minam/Documents/Last Year/Design of Autonomous/ros2_nodes/ekf_localization_node.py'"
echo "================================================================"
