# detroit_arm 🦾

![dual_arm](./docs/dual_arm.png "dual_arm.png")

## Project Overview

The detroit_arm is a dual-arm semi-humanoid robot platform designed for 
research in robotic manipulation, whole-body control, and human-robot interaction. 
The system features two 6-DoF DaMiao/ROBSTRIDE arms with DM-J6216P-driven grippers, 
mounted on a semi-humanoid torso.

## Hardware Platform

- **Arms**: 2 × 6-DoF DaMiao/ROBSTRIDE arms
- **Grippers**: 2 × DM-J6216P-driven two-finger grippers
- **Control Architecture**: ROS 2 Humble + Gazebo Fortress (ign gazebo) + CycloneDDS
- **Simulator**: Gazebo Fortress with triangle-mesh physics (DART physics engine)
- **Simulation Features**: Straight-zero pose, mimic finger geometry, collision checking

## Software Stack

- **ROS 2**: Humble logger, MoveIt 2 (planned), ros2_control (pending)
- **Gazebo**: Fortress with irt gazebo physics, DART physics engine
- **Python Dependencies**: verify_description.py, derive_joint_limits.py, solve_straight_zero.py, generate_collision_meshes.py
- **URDF Description**: REP-199 arm/gripper split with massless flange/tool0 frames
- **Launch Files**: display.launch.py, gazebo.launch.py with configurable urdf argument

## Project Structure

```
detroit_arm/
├── description/           # ROS 2 package (detroit_arm_description)
│   ├── urdf/              # Xacro macros (arm, gripper, assemblies)
│   ├── launch/            # launch files (display, gazebo)
│   ├── config/            # RViz configs, joint names
│   ├── meshes/            # STL visual and collision meshes
│   ├── scripts/           # verification and utility scripts
│   └── README.md          # package-level documentation
├── docs/                  # Documentation files
│   ├── KINEMATICS_AND_FRAMES.md
│   ├── URDF_WORKFLOW.md
│   └── CALIBRATION_AND_LIMITS.md
├── build/                 # colcon build directory
├── install/               # installation directory
├── log/                   # log files
└── scripts/               # workspace-level scripts
```

## Control Objectives (Upcoming)

- **MoveIt 2 Integration**: SRDF with allowed-collision matrix, planner configs, controllers.yaml
- **ros2_control**: hardware interface, real-time hardware control
- **Whole-body control**: posture control, whole-body task priority stacking
- **Human-robot interaction**: voice control, gesture recognition, shared autonomy
- **Safety systems**: torque limiting, speed limits, emergency stop, hand-eye collision checking
- **Simulation-to-real**: sim-to-real transfer with domain randomization, parameter identification

## Build & Installation

```bash
# From workspace root
source /opt/ros/humble/setup.bash
cd /home/mohany/Projects/gp/arm
colcon build --packages-select detroit_arm_description --symlink-install
source install/setup.bash
```

## Running the Project

### RViz2 Visualization (single arm)
```bash
ros2 launch detroit_arm_description display.launch.py
```

### RViz2 Visualization (dual arm)
```bash
ros2 launch detroit_arm_description display.launch.py urfd:=detroit_dual_arm
```

### Gazebo Simulation (single arm)
```bash
ros2 launch detroit_arm_description gazebo.launch.py
```

### Gazebo Simulation (dual arm)
```bash
ros2 launch detroit_arm_description gazebo.launch.py urfd:=detroit_dual_arm z:=0.0
```

## Verification

Run the full verification suite:

```bash
source /opt/ros/humble/setup.bash
cd /home/mohany/Projects/gp/arm
python3 src/detroit_arm_description/scripts/verify_description.py --samples 1500
```

**Result**: ALL CHECKS PASSED (1500 random configurations, seed=1, 0 collisions)

## Pending / Next Steps

- **MoveIt 2 & ros2_control**: SRDF, planner configs, controllers.yaml
- **Hardware calibration**: mechanical stops, encoder offsets, torso clearance
- **Safety**: torque/current limiting, speed limits, emergency stop
- **S2R transfer**: simulation-to-real parameter identification
- **HRI**: voice control, gesture recognition, shared autonomy

## Repository

This project is hosted on GitHub: https://github.com/Mohammed159159/detroit_arm

The repository contains:
- URDF/Xacro description macros
- Gazebo simulation configurations
- RViz2 visualization configs
- Verification and utility scripts
- Documentation files
- Build and run instructions
EOF
