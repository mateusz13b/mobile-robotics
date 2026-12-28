#!/bin/bash
# Installs ROS 2 Jazzy and its build tools on Ubuntu 24.04. Needs sudo; safe to run again.
# Everything else the projects need is installed by rosdep, see the README of the project.
set -euo pipefail

source /etc/os-release
if [ "$VERSION_ID" != 24.04 ]; then
  echo "This needs Ubuntu 24.04, not $PRETTY_NAME." >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y curl gnupg software-properties-common
sudo add-apt-repository -y universe
key=/usr/share/keyrings/ros-archive-keyring.gpg
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key |
  sudo gpg --dearmor --yes -o "$key"
echo "deb [arch=$(dpkg --print-architecture) signed-by=$key] http://packages.ros.org/ros2/ubuntu noble main" |
  sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt-get update
sudo apt-get install -y git ros-jazzy-desktop ros-dev-tools

[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update --rosdistro jazzy
echo "Done. In every new terminal: source /opt/ros/jazzy/setup.bash"
