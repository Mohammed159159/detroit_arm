#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# Install all dependencies for detroit_arm_description on
#   Ubuntu 22.04 LTS + ROS 2 Humble
#
# Usage (from the workspace root):
#   bash scripts/install_dependencies.sh            # install + configure CycloneDDS
#   bash scripts/install_dependencies.sh --check    # only report what is missing
#
# The script is idempotent: packages already present are skipped by apt and
# the RMW_IMPLEMENTATION line is added to ~/.bashrc only once.
# -----------------------------------------------------------------------------

set -euo pipefail

ROS_DISTRO_EXPECTED="humble"
ROS_PREFIX="/opt/ros/${ROS_DISTRO_EXPECTED}"

# ---------------------------------------------------------------------------
# Package list
# ---------------------------------------------------------------------------
PACKAGES=(
  # --- URDF / description / mesh tooling ----------------------------------
  ros-humble-urdf
  ros-humble-xacro
  python3-vtk9

  # --- Visualisation (RViz2 + joint sliders) --------------------------------
  ros-humble-robot-state-publisher
  ros-humble-joint-state-publisher
  ros-humble-joint-state-publisher-gui
  ros-humble-rviz2

  # --- Simulation: ROS 2 <-> Gazebo Fortress (ign gazebo) bridge ------------
  ros-humble-ros-gz
  ros-humble-ros-gz-sim
  ros-humble-ros-gz-bridge
  ros-humble-ros-gz-interfaces
  ros-humble-ign-ros2-control

  # --- MoveIt 2 (planning, Servo, Setup Assistant, config helpers) ----------
  ros-humble-moveit
  ros-humble-moveit-setup-assistant
  ros-humble-moveit-configs-utils

### Middleware: Joint controllers
  ros-humble-joint-state-broadcaster
  ros-humble-joint-trajectory-controller
  ros-humble-ros2-controllers
  # --- Middleware: CycloneDDS RMW
  ros-humble-rmw-cyclonedds-cpp

  # --- Bimanual IK / QP stack (later phase, verified on Humble) -------------
  ros-humble-pinocchio
)

# ---------------------------------------------------------------------------
# Pre-flight checks
# ---------------------------------------------------------------------------
if [[ ! -f "${ROS_PREFIX}/setup.bash" ]]; then
  echo "ERROR: ROS 2 ${ROS_DISTRO_EXPECTED} not found at ${ROS_PREFIX}." >&2
  echo "       Install ROS 2 Humble first: https://docs.ros.org/en/humble/Installation.html" >&2
  exit 1
fi

if [[ "$(lsb_release -rs 2>/dev/null || echo unknown)" != "22.04" ]]; then
  echo "WARNING: this script targets Ubuntu 22.04; detected '$(lsb_release -ds 2>/dev/null || echo unknown)'." >&2
fi

# ---------------------------------------------------------------------------
# --check mode: report missing packages without installing anything
# ---------------------------------------------------------------------------
if [[ "${1:-}" == "--check" ]]; then
  missing=0
  for pkg in "${PACKAGES[@]}"; do
    if dpkg -s "${pkg}" >/dev/null 2>&1; then
      printf "  [ok]      %s\n" "${pkg}"
    else
      printf "  [missing] %s\n" "${pkg}"
      missing=$((missing + 1))
    fi
  done
  echo
  echo "Missing packages: ${missing}"
  command -v ign >/dev/null 2>&1 \
    && echo "Gazebo Fortress: $(ign gazebo --versions 2>/dev/null | head -1)" \
    || echo "Gazebo Fortress (ign gazebo) NOT found - install: sudo apt install ignition-fortress"
  exit 0
fi

# ---------------------------------------------------------------------------
# Install packages
# ---------------------------------------------------------------------------
if [[ "${EUID}" -eq 0 ]]; then
  echo "ERROR: run this script as a normal user (it calls sudo itself)." >&2
  exit 1
fi

echo "==> Updating apt package lists ..."
sudo apt-get update

echo "==> Installing ${#PACKAGES[@]} ROS 2 ${ROS_DISTRO_EXPECTED} packages ..."
sudo apt-get install -y "${PACKAGES[@]}"

# ---------------------------------------------------------------------------
# Middleware: CycloneDDS RMW
#   Note: nodes started with RMW_IMPLEMENTATION=rmw_cyclonedds_cpp are NOT
#   compatible with nodes using another RMW (FastDDS, ...). Set it for every
#   terminal / service that talks to the robot stack.
# ---------------------------------------------------------------------------
RMW_LINE='export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
BASHRC="${HOME}/.bashrc"

if grep -qxF "${RMW_LINE}" "${BASHRC}" 2>/dev/null; then
  echo "==> ${RMW_LINE} already present in ${BASHRC}"
else
  echo "==> Adding '${RMW_LINE}' to ${BASHRC}"
  {
    echo ""
    echo "# ROS 2 middleware: CycloneDDS (detroit_arm_description)"
    echo "${RMW_LINE}"
  } >> "${BASHRC}"
fi

echo
echo "==> Done. Open a new shell (or 'source ~/.bashrc'), then:"
echo "    source /opt/ros/${ROS_DISTRO_EXPECTED}/setup.bash"
echo "    cd <workspace_root>"
echo "    colcon build --packages-select detroit_arm_description"
echo "    source install/setup.bash"
