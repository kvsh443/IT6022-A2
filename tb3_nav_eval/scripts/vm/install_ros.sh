#!/usr/bin/env bash
set -e

. /etc/os-release
if [ "$VERSION_CODENAME" != "noble" ]; then
  echo "ROS 2 Jazzy needs Ubuntu 24.04 (noble). This system is $PRETTY_NAME."
  exit 1
fi

sudo apt update
sudo apt install -y software-properties-common curl rsync
sudo add-apt-repository -y universe

if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi

sudo apt update
sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools \
  ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-description \
  ros-jazzy-turtlebot3-teleop ros-jazzy-teleop-twist-keyboard \
  python3-matplotlib python3-pandas

add_line() {
  grep -qxF "$1" ~/.bashrc || echo "$1" >> ~/.bashrc
}
add_line "source /opt/ros/jazzy/setup.bash"
add_line "export TURTLEBOT3_MODEL=burger"
add_line "[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash"

sudo mkdir -p /ws/src /ws/results
sudo chown -R "$USER:$USER" /ws

echo "Done. Open a new terminal, then run one of the run_*.sh launchers."
