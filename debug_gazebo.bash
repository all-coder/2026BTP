#!/usr/bin/env bash

# Do NOT use set -e: we want diagnostics to continue after Gazebo crashes.
set -uo pipefail

WS="$HOME/main/btp/2026BTP"
OUT="$WS/gazebo_debug_$(date +%Y%m%d_%H%M%S)"

mkdir -p "$OUT"

echo "Debug output: $OUT"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export RCUTILS_COLORIZED_OUTPUT=0
export RCUTILS_LOGGING_BUFFERED_STREAM=1

# Allow core dumps.
ulimit -c unlimited || true

###############################################################################
# 1. SYSTEM INFORMATION
###############################################################################

{
    echo "===== DATE ====="
    date

    echo
    echo "===== OS ====="
    uname -a
    lsb_release -a 2>/dev/null || cat /etc/os-release

    echo
    echo "===== ROS DISTRO ====="
    echo "ROS_DISTRO=${ROS_DISTRO:-}"
    echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-}"

    echo
    echo "===== ENVIRONMENT PATHS ====="
    echo "AMENT_PREFIX_PATH:"
    echo "${AMENT_PREFIX_PATH:-}" | tr ':' '\n'

    echo
    echo "LD_LIBRARY_PATH:"
    echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n'

} > "$OUT/system.txt" 2>&1


###############################################################################
# 2. PACKAGE VERSIONS
###############################################################################

{
    echo "===== GAZEBO VERSION ====="
    gz sim --version || true

    echo
    echo "===== IMPORTANT DEBIAN PACKAGES ====="
    dpkg -l | grep -E \
        'ros-jazzy-(gz-ros2-control|ros2-control|ros2-controllers|ros-gz|controller-manager)' \
        || true

    echo
    echo "===== PACKAGE POLICY ====="
    apt-cache policy \
        ros-jazzy-gz-ros2-control \
        ros-jazzy-ros2-control \
        ros-jazzy-ros2-controllers \
        ros-jazzy-ros-gz \
        ros-jazzy-controller-manager \
        2>/dev/null || true

} > "$OUT/packages.txt" 2>&1


###############################################################################
# 3. ROS PACKAGE LOCATIONS
###############################################################################

{
    for pkg in \
        dsr_gazebo2 \
        dsr_bringup2 \
        dsr_description2 \
        controller_manager \
        hardware_interface \
        gz_ros2_control
    do
        echo "===== $pkg ====="
        ros2 pkg prefix "$pkg" 2>&1 || true
        echo
    done

} > "$OUT/package_locations.txt"


###############################################################################
# 4. DOOSAN GIT VERSION
###############################################################################

{
    echo "===== DOOSAN BRANCH ====="
    git -C "$WS/src/doosan-robot2" branch --show-current || true

    echo
    echo "===== DOOSAN COMMIT ====="
    git -C "$WS/src/doosan-robot2" log -1 --oneline || true

    echo
    echo "===== DOOSAN STATUS ====="
    git -C "$WS/src/doosan-robot2" status --short || true

} > "$OUT/doosan_git.txt" 2>&1


###############################################################################
# 5. FIND ROS2_CONTROL / GAZEBO CONFIGURATION
###############################################################################

{
    echo "===== GazeboSimSystem occurrences ====="
    grep -RIn \
        --exclude-dir=build \
        --exclude-dir=install \
        "GazeboSimSystem" \
        "$WS/src" || true

    echo
    echo "===== ros2_control blocks ====="
    grep -RIn \
        --exclude-dir=build \
        --exclude-dir=install \
        "<ros2_control" \
        "$WS/src" || true

    echo
    echo "===== joint_1 occurrences ====="
    grep -RIn \
        --exclude-dir=build \
        --exclude-dir=install \
        'joint_1' \
        "$WS/src/doosan-robot2" || true

    echo
    echo "===== gz_ros2_control plugin occurrences ====="
    grep -RIn \
        --exclude-dir=build \
        --exclude-dir=install \
        -E 'gz_ros2_control|libgz_ros2_control-system|IgnitionSystem|ign_ros2_control' \
        "$WS/src/doosan-robot2" || true

} > "$OUT/robot_control_config.txt" 2>&1


###############################################################################
# 6. CHECK SHARED LIBRARIES
###############################################################################

{
    echo "===== libgz_hardware_plugins.so ====="

    if [[ -f /opt/ros/jazzy/lib/libgz_hardware_plugins.so ]]; then
        ls -lh /opt/ros/jazzy/lib/libgz_hardware_plugins.so
        echo
        ldd /opt/ros/jazzy/lib/libgz_hardware_plugins.so
    else
        echo "NOT FOUND"
    fi

    echo
    echo "===== libgz_ros2_control-system.so ====="

    if [[ -f /opt/ros/jazzy/lib/libgz_ros2_control-system.so ]]; then
        ls -lh /opt/ros/jazzy/lib/libgz_ros2_control-system.so
        echo
        ldd /opt/ros/jazzy/lib/libgz_ros2_control-system.so
    else
        echo "NOT FOUND"
    fi

} > "$OUT/libraries.txt" 2>&1


###############################################################################
# 7. LOOK FOR DUPLICATE ROS2_CONTROL LIBRARIES
###############################################################################

{
    echo "===== possible duplicate libraries ====="

    find "$WS/install" /opt/ros/jazzy \
        \( \
            -name 'libgz_hardware_plugins.so' \
            -o -name 'libgz_ros2_control-system.so' \
            -o -name 'libcontroller_manager.so' \
            -o -name 'libhardware_interface.so' \
        \) \
        -print 2>/dev/null || true

} > "$OUT/duplicate_libraries.txt"


###############################################################################
# 8. ROS DOCTOR
###############################################################################

ros2 doctor --report > "$OUT/ros2_doctor.txt" 2>&1 || true


###############################################################################
# 9. RUN DOOSAN GAZEBO
###############################################################################

echo
echo "========================================================"
echo "Starting Gazebo..."
echo "Crash output will be written to:"
echo "$OUT/gazebo.log"
echo "========================================================"
echo

cd "$WS"

ros2 launch dsr_bringup2 dsr_bringup2_gazebo.launch.py \
    mode:=virtual \
    model:=m1013 \
    host:=127.0.0.1 \
    port:=12346 \
    name:=dsr01 \
    x:=0 \
    y:=0 \
    z:=0 \
    gz:=true \
    gui:=false \
    2>&1 | tee "$OUT/gazebo.log"

LAUNCH_RC=${PIPESTATUS[0]}

echo "$LAUNCH_RC" > "$OUT/launch_return_code.txt"


###############################################################################
# 10. COLLECT CRASH INFORMATION
###############################################################################

{
    echo "===== RECENT COREDUMPS ====="

    coredumpctl list --no-pager --since "10 minutes ago" 2>&1 || true

    echo
    echo "===== RECENT GAZEBO / GZ COREDUMP ====="

    coredumpctl info --no-pager 2>&1 | head -200 || true

} > "$OUT/coredump.txt"


###############################################################################
# 11. EXTRACT IMPORTANT ERROR LINES
###############################################################################

grep -nEi \
    'segmentation|stack trace|GazeboSimSystem|Loading joint|initial value|controller_manager|error|failed|fatal' \
    "$OUT/gazebo.log" \
    > "$OUT/important_lines.txt" || true


echo
echo "========================================================"
echo "DEBUGGING COMPLETE"
echo "========================================================"
echo
echo "Output directory:"
echo "  $OUT"
echo
echo "Most useful files:"
echo "  $OUT/important_lines.txt"
echo "  $OUT/packages.txt"
echo "  $OUT/package_locations.txt"
echo "  $OUT/duplicate_libraries.txt"
echo "  $OUT/robot_control_config.txt"
echo "  $OUT/coredump.txt"
echo
