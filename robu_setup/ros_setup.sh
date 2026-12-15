#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_common.sh"
source "$SCRIPT_DIR/rpi_detect.sh"

append_once() {
    local line="$1"
    if ! grep -Fqx "$line" "$HOME/.bashrc" 2>/dev/null; then
        echo "$line" >> "$HOME/.bashrc"
    fi
}

install_locale() {
    sudo apt update
    sudo apt upgrade -y

    sudo apt install -y locales
    sudo locale-gen en_US en_US.UTF-8
    sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 LC_NUMERIC=en_US.UTF-8
    export LANG=en_US.UTF-8
}

setup_ros_repository() {
    sudo apt install -y software-properties-common curl
    sudo add-apt-repository -y universe

    export ROS_APT_SOURCE_VERSION
    ROS_APT_SOURCE_VERSION="$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')"

    curl -L -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo "${VERSION_CODENAME}")_all.deb"

    sudo dpkg -i /tmp/ros2-apt-source.deb
    sudo apt update
    sudo apt install -y ros-dev-tools
}

ros_gui_enabled() {
    if ! is_raspberry_pi; then
        return 0
    fi
    ubuntu_desktop_is_installed
}

install_ros_distribution() {
    require_ubuntu_2404
    if is_raspberry_pi; then
        if ros_gui_enabled; then
            echo "[ROBU] Ubuntu Desktop detected on Raspberry Pi: enabling ROS GUI tools."
            sudo apt install -y ros-jazzy-desktop
        else
            echo "[ROBU] No Ubuntu Desktop on Raspberry Pi: installing ROS without GUI tools."
            sudo apt install -y --no-install-recommends ros-jazzy-ros-base
        fi
    else
        sudo apt install -y ros-jazzy-desktop-full
    fi
    append_once 'source /opt/ros/jazzy/setup.bash'
    source_ros_environment jazzy
}

check_ros_environment() {
    if [ "${ROS_DISTRO:-}" != jazzy ]; then
        echo "Only ROS 2 Jazzy is permitted. Source /opt/ros/jazzy/setup.bash first."
        return 1
    fi

    if [ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
        echo "ROS setup file not found: /opt/ros/$ROS_DISTRO/setup.bash"
        return 1
    fi
}

install_optional_ros_binary() {
    local package="$1" candidate status
    shift
    if candidate=$(apt_candidate_version "$package"); then
        sudo apt install -y "$@" "$package"
    else
        status=$?
        if [ "$status" -eq 1 ]; then
            echo "[ROBU] Skipping $package: no APT candidate for this system."
        else
            robu_record_failure "$status" "$package" "Cannot check APT availability"
        fi
    fi
}

install_headless_navigation() {
    # navigation2 includes RViz plugins; nav2-bringup also pulls Gazebo/Turtlebot
    # simulations. Keep their runtime components without those GUI metapackages.
    local component
    local -a packages=()
    for component in amcl behavior-tree behaviors bt-navigator collision-monitor \
        constrained-smoother controller core costmap-2d dwb-controller graceful-controller \
        lifecycle-manager map-server mppi-controller msgs navfn-planner planner \
        regulated-pure-pursuit-controller rotation-shim-controller route simple-commander \
        smac-planner smoother theta-star-planner util velocity-smoother voxel-grid waypoint-follower; do
        packages+=("ros-${ROS_DISTRO}-nav2-$component")
    done
    packages+=("ros-${ROS_DISTRO}-opennav-docking" "ros-${ROS_DISTRO}-opennav-docking-bt"
               "ros-${ROS_DISTRO}-opennav-docking-core")
    sudo apt install -y --no-install-recommends "${packages[@]}"
}

install_ros_packages() {
    check_ros_environment || return 1

    local -a apt_options=(-y)
    if ! ros_gui_enabled; then
        apt_options+=(--no-install-recommends)
    fi
    sudo apt install "${apt_options[@]}" \
        "ros-${ROS_DISTRO}-ros2-control" \
        "ros-${ROS_DISTRO}-ros2-controllers" \
        "ros-${ROS_DISTRO}-dynamixel-sdk" \
        "ros-${ROS_DISTRO}-dynamixel-interfaces" \
        "ros-${ROS_DISTRO}-dynamixel-hardware-interface" \
        "ros-${ROS_DISTRO}-canopen-ros2-control" \
        "ros-${ROS_DISTRO}-moveit-py" \
        "ros-${ROS_DISTRO}-tf-transformations" \
        "ros-${ROS_DISTRO}-cartographer" \
        "ros-${ROS_DISTRO}-cartographer-ros" \
        "ros-${ROS_DISTRO}-rosbridge-server" \
        "ros-${ROS_DISTRO}-joint-state-publisher" \
        "ros-${ROS_DISTRO}-twist-mux" \
        "ros-${ROS_DISTRO}-joy" \
        "ros-${ROS_DISTRO}-rmw-cyclonedds-cpp" \
        python3-colcon-clean \
        joystick

    if ros_gui_enabled; then
        sudo apt install -y \
            "ros-${ROS_DISTRO}-ros-gz" \
            "ros-${ROS_DISTRO}-moveit" \
            "ros-${ROS_DISTRO}-navigation2" \
            "ros-${ROS_DISTRO}-nav2-bringup" \
            "ros-${ROS_DISTRO}-joint-state-publisher-gui" \
            "ros-${ROS_DISTRO}-rqt-image-view"
    else
        sudo apt install -y --no-install-recommends \
            "ros-${ROS_DISTRO}-moveit-planners" \
            "ros-${ROS_DISTRO}-moveit-plugins" \
            "ros-${ROS_DISTRO}-ros-gz-bridge"
        install_headless_navigation
    fi

    if is_raspberry_pi; then
        install_optional_ros_binary "ros-${ROS_DISTRO}-topic-based-ros2-control" "${apt_options[@]:1}"
        if ros_gui_enabled; then
            # Only on desktop-equipped Pi systems, and only if released for ARM.
            install_optional_ros_binary "ros-${ROS_DISTRO}-gz-ros2-control"
            install_optional_ros_binary "ros-${ROS_DISTRO}-synapticon-ros2-control"
        fi
    else
        # Webots remains PC-only; it is not part of the Raspberry Pi runtime.
        sudo apt install -y \
            "ros-${ROS_DISTRO}-camera-ros" \
            "ros-${ROS_DISTRO}-gz-ros2-control" \
            "ros-${ROS_DISTRO}-webots-ros2-control" \
            "ros-${ROS_DISTRO}-synapticon-ros2-control"
        # Not available as an amd64 binary for Jazzy: skip instead of aborting the whole apt call.
        install_optional_ros_binary "ros-${ROS_DISTRO}-topic-based-ros2-control"
    fi
}

setup_paths() {
    append_once 'export PATH="$PATH:$HOME/work/.robu/scripts"'
}

install_optional_pc_setup() {
    if ! is_raspberry_pi && [ -f "./turtlebot_setup.sh" ]; then
        bash ./turtlebot_setup.sh
    fi
}

main() {
    require_ubuntu_2404
    echo "Installing ROS"
    install_locale
    setup_ros_repository
    install_ros_distribution
    install_ros_packages
    setup_paths
    install_optional_pc_setup

}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
    if robu_setup_report; then exit 0; else exit 1; fi
fi
