# Hector Simulation Project Analysis Report

## Project Overview

**Project Name**: HECTOR - Humanoid for Enhanced ConTrol and Open-source Research

**Developer**: USC Dynamic Robotics and Control Laboratory

**Project Type**: MATLAB/Simulink Bipedal Humanoid Robot Simulation Software

**License**: 3-Clause BSD License (Open Source)

## Core Functionality

This project is a complete humanoid robot simulation system based on MATLAB/Simulink, primarily used for:
1. Bipedal robot dynamics simulation
2. Force-and-Moment-based Model Predictive Control (MPC)
3. Highly dynamic gait control and planning
4. Research on robot walking, hopping, running, and other locomotion modes

## Technical Architecture

### 1. Core Dependencies

- **MATLAB & Simulink 2023a+**: Main development platform
- **Simscape Multibody**: Physics engine and mechanical system modeling
- **CasADi**: Symbolic computation and optimization framework
- **qpOASES**: Quadratic programming solver (for MPC real-time optimization)

### 2. System Requirements

- Recommended: Windows 10 and above
- Linux systems can run but may require path adjustments

## Project Structure

```
Hector_Simulation-Matlab_Simulation/
├── Hector_Simulation.slx          # Main Simulink simulation model
├── Initiate_Simulation.m          # Simulation initialization script
├── Functions/                      # Core control algorithm library
│   ├── LocomotionMPC_qpoases.m    # MPC controller implementation
│   ├── Swing_PD.m                 # Swing leg PD control
│   ├── JacobianMapping.m          # Jacobian mapping
│   ├── Formulate_Contact_Jacobian.m  # Contact Jacobian calculation
│   ├── Arm_Controller.m           # Arm controller
│   ├── AssignMPCStage.m          # MPC stage assignment
│   └── misc/                      # Utility functions
│       ├── foot_to_joint.m       # Foot to joint mapping
│       ├── Rx.m, Ry.m, Rz.m      # Rotation matrices
├── Readme.md                      # Documentation
└── License.md                     # BSD License
```

## Core Algorithm Details

### 1. Model Predictive Control (MPC) - `LocomotionMPC_qpoases.m`

**Algorithm Features**:
- Force-and-moment-based MPC framework
- Prediction horizon: 10 steps
- Real-time quadratic programming using qpOASES
- Multiple gait mode support (standing, walking, hopping)

**Key Parameters**:
- Gait cycle: 0.4 seconds (adjustable)
- MPC sampling time: 0.04 seconds
- Optimization variables: 12×h (h=10 prediction steps)
- Constraint count: 34×h

**Implemented Features**:
- Center of mass position and velocity tracking
- Attitude stabilization control
- Contact force optimization
- Euler angle continuity handling (2π=0 relation)

### 2. Swing Leg Control - `Swing_PD.m`

**Control Strategy**:
- Heuristic foot placement policy
- Adaptive frequency gait planning
- PD feedback control

**Key Functions**:
- Foot trajectory planning (lift height: 0.12m)
- Gait scheduler (walking/hopping/running)
- Velocity feedback compensation
- Body attitude compensation

**PD Gains**:
```matlab
Kp = diag([100 100 100 100 5])    # Position gains
Kd = diag([2 2 2 2 0.1])          # Velocity gains
```

### 3. Contact Jacobian Calculation - `Formulate_Contact_Jacobian.m`

**Functionality**: 
- Computes Jacobian matrix for foot contact points
- Establishes mapping from generalized contact forces to joint torques

**Outputs**:
- Contact_Jacobian: [12×5] Jacobian matrix
- Rotm_foot: Foot orientation matrix

**Robot Leg Configuration**:
- 5 joints per leg: hip_yaw, hip_roll, hip_pitch, knee, ankle
- Symbolic computation using CasADi for automatic differentiation

### 4. Jacobian Mapping - `JacobianMapping.m`

**Functionality**: Maps MPC output contact forces and moments to joint actuation torques

**Mapping Relation**:
```
τ = J_c^T × (-u)
```
Where:
- τ: Joint torque vector
- J_c: Contact Jacobian
- u: MPC output generalized forces

### 5. Arm Controller - `Arm_Controller.m`

**Control Modes**:
1. Heuristic arm swing: Arm motion coordinated with opposite leg
2. Fixed position: Arms maintain fixed posture

**Joint Configuration**:
- 3 joints per arm: shoulder_roll, shoulder_pitch, elbow
- PD control gains: Kp=50, Kd=2

## Robot Model Parameters

### Physical Parameters

**Initial State**:
- Initial height: 0.525m
- Initial velocity: [0, 0, 0] m/s
- Initial attitude: [0, 0, 0] deg

**Joint Limits**:
- Hip Yaw: ±30°
- Hip Roll: ±18°
- Hip Pitch: -120° ~ 120°
- Knee: -160° ~ -15°
- Ankle: -75° ~ 75°

**Contact Parameters**:
- Ground stiffness: 1×10^5 N/m
- Ground damping: 1×10^3 N·s/m
- Friction coefficient: μ_s = μ_k = 1.0
- Contact point configuration: 15 points per foot (3 rows × 5 points)

### Control Parameters

**Gait Parameters**:
- Gait modes: 0=standing, 1=walking, 2=hopping, 3=running
- Default gait cycle: 0.4 seconds
- Prediction horizon: 10 steps
- Step feedback coefficient: K_step = 0.03

## Key Academic Contributions

This project implements algorithms from the following paper:

**Paper Title**: "Force-and-moment-based model predictive control for achieving highly dynamic locomotion on bipedal robots"

**Authors**: Junheng Li, Quan Nguyen

**Published**: 2021 IEEE Conference on Decision and Control (CDC)

**Core Innovations**:
1. Force-and-moment-based MPC framework, breaking traditional ZMP method limitations
2. Achievement of highly dynamic bipedal locomotion (including running, hopping)
3. Open-source implementation for research reproduction and extension

**Related Research**:
- Adaptive frequency MPC for uneven terrain walking
- Dynamic gait transitions
- Robust control design

## Usage Instructions

### Installation Steps

1. Download and extract the simulation software to desired directory
2. Download CasADi MATLAB library to the same directory
3. Install MATLAB 2023a or later version

### Running Procedure

1. Launch MATLAB 2023a+
2. Add entire simulation folder and CasADi library to MATLAB path
3. Run `Initiate_Simulation.m` to load model and parameters
4. Open `Hector_Simulation.slx` and modify as needed
5. Press Ctrl+D to build model
6. Run simulation in Mechanics Explorer (note: not real-time)
7. Optional: Comment/uncomment arm assembly and control

### Configurable Parameters

In `Initiate_Simulation.m`, you can modify:

**Gait Parameters**:
```matlab
gait = 1;            % Gait mode selection
gaitcycle = 0.4;     % Gait cycle period
lift_height = 0.12;  % Foot lift height
```

**MPC Parameters**:
```matlab
h = 10;                    % Prediction horizon
dt_MPC = gaitcycle/10;     % MPC sampling time
```

**Physical Parameters**:
```matlab
contact_stiffness = 1e5;   % Contact stiffness
contact_damping = 1e3;     % Contact damping
mu_s = 1.0;                % Static friction coefficient
```

**Initial State**:
```matlab
body_z0 = 0.525;           % Initial height
body_v0 = [0 0 0];         % Initial velocity
```

## Extended Features

### 1. Uneven Terrain Support

Code includes grid terrain definition functionality:
```matlab
x_grid = -1:0.01:5;
y_grid = -1:0.01:1;
[X,Y] = meshgrid(x_grid,y_grid);
z_heights = [0.05*cos(2*pi*X)-0.05]';
```

To use, switch to "Mesh Grid Surface" in Simulink model

### 2. Variable-Step MPC

Supports adaptive sampling time MPC, implemented via `AssignMPCStage.m`:
- Can dynamically adjust MPC sampling time based on gait phase
- Applicable for adaptive frequency gait control

### 3. Optional Arm Module

Controlled by setting `addArm` variable:
```matlab
addArm = 0;  % Without arms
addArm = 1;  % With arms
```

## Technical Advantages

1. **Fully Open Source**: Complete simulation and control code provided
2. **High Dynamic Performance**: Supports challenging motions like running and hopping
3. **Advanced Algorithms**: Based on latest force-moment MPC framework
4. **Easy to Extend**: Modular design facilitates adding new features
5. **Academic Support**: Backed by corresponding academic papers and theory
6. **Visualization**: 3D visualization using Simscape Multibody

## Application Scenarios

1. **Research**: Bipedal robot control algorithm research
2. **Education**: Robotics and control theory course teaching
3. **Development**: Humanoid robot controller design and testing
4. **Validation**: Controller algorithm simulation before real robot deployment

## Potential Improvement Directions

1. **Real-time Optimization**: Current simulation is non-real-time, can optimize solver speed
2. **Robustness Enhancement**: Add external force disturbance handling
3. **Terrain Awareness**: Integrate vision/perception systems
4. **Learning Methods**: Combine machine learning for gait optimization
5. **Hardware Interface**: Add interface to real robots

## Contact Information

**Project Lead**: Junheng Li
**Email**: junhengl@usc.edu

**Acknowledgments**: 
- Zhanhao Le
- Han Gong

For contributions to the open-source software.

## Citation Format

If using this software for research, please cite:

```bibtex
@inproceedings{li2021force,
  title={Force-and-moment-based model predictive control for achieving highly dynamic locomotion on bipedal robots},
  author={Li, Junheng and Nguyen, Quan},
  booktitle={2021 60th IEEE Conference on Decision and Control (CDC)},
  pages={1024--1030},
  year={2021},
  organization={IEEE}
}
```

## Summary

The Hector simulation project is a fully-featured, technically advanced bipedal humanoid robot simulation platform. It not only implements the latest force-moment MPC control algorithm but also provides complete open-source code and detailed documentation, making it ideal for researchers and students in the field of robot control.

**Key Features**:
- ✅ Complete bipedal robot dynamics model
- ✅ Advanced MPC control framework
- ✅ Multiple gait modes (standing/walking/hopping/running)
- ✅ Modular, extensible code structure
- ✅ Complete open-source and academic support
- ✅ 3D visualization simulation environment

**Target Audience**:
- Robotics researchers
- Control theory researchers
- Robotics engineering students
- Humanoid robot developers

This project provides an excellent starting point and reference implementation for bipedal robot control research.
