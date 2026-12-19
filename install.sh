#!/bin/bash
echo "╔══╣ Setup: SOBITS Sim Worlds (STARTING) ╠══╗"


# Install Gazebo Harmonic
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update
sudo apt-get install -y \
    gz-harmonic

# Clone required packages
DIR=`pwd`
cd ..

# "name" (TeamSOBITS, $ROS_DISTRO-devel) or "name|url|branch"; existing checkouts are kept.
ros_packages=(
    "gz_human_sim"
    "tmc_wrs_gz"
    "aws_small_house_world"
    "sobits_interfaces"
    "sobits_robot_descriptor"
    # MuJoCo backend: our fork (runtime spawn, camera_near, ...); the 0.1.2 binary lacks it.
    "mujoco_ros2_control|https://github.com/TeamSOBITS/mujoco_ros2_control.git|main"
    # Isaac backend: the host-side runner and URDF -> USD converter (not a colcon package).
    "urdf2usd_ros|https://github.com/TeamSOBITS/urdf2usd_ros.git|main"
)

names=()
for entry in "${ros_packages[@]}"; do
    IFS='|' read -r name url branch <<< "${entry}"
    url=${url:-https://github.com/TeamSOBITS/${name}.git}
    branch=${branch:-$ROS_DISTRO-devel}
    names+=("${name}")
    if [ -d "${name}" ]; then
        echo "Skipping clone: ${name} already exists."
    else
        echo "Cloning: ${name} (${branch})"
        git clone --recurse-submodules -b "${branch}" "${url}" "${name}"
    fi

    # Check if install.sh exists in each package
    if [ -f ${name}/install.sh ]; then
        echo "Running install.sh in ${name}."
        (cd ${name} && bash install.sh)
    fi
done

# ROS dependencies (package.xml) of this package and the cloned ones, e.g. mujoco_vendor for the fork.
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update
rosdep install -r -y -i --from-paths ${DIR}
for name in "${names[@]}"; do
    rosdep install -r -y -i --from-paths ${DIR}/../${name}
done

# The offline asset tools (export, validate, SimReady / ToxSam importers) use their own Python
# environments: see "Tool environments" in README.md and requirements-tools.txt.

cd ${DIR}

echo "╚══╣ Setup: SOBITS Sim Worlds (FINISHED) ╠══╝"
