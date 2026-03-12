# Stanford Arm Trajectory Planning and Animation (MATLAB)

This project implements trajectory planning for a **Stanford-type robot manipulator** in MATLAB, including both **joint-space motion** and **Cartesian-space motion**, along with a simple **3D animation** of the robot arm.

The implementation was developed in **MATLAB R2022b** with **UTF-8** encoding.

---

## Overview

This project is divided into four main scripts:

- `Project2_Step1_Calc.m` — computes inverse kinematics solutions for points A, B, and C
- `Project2_Step2_Joint.m` — performs **Joint Move** trajectory planning using **LSPB**
- `Project2_Step3_Cartesian.m` — performs **Cartesian Move** trajectory planning using **LSPB** and inverse kinematics
- `Project2_Step4_Animation.m` — visualizes the planned motion with a 3D robot animation

The overall path is planned from **A → B → C**.

---

## Key Features

- Inverse kinematics for three target poses
- Branch selection for continuous motion
- Joint-space trajectory planning with **LSPB (Linear Segment with Parabolic Blend)**
- Cartesian-space trajectory planning with inverse kinematics back-solving
- Smooth trajectory generation for position, velocity, and acceleration
- 3D end-effector path visualization
- Stanford arm animation with trajectory trail and live coordinate display

---

## Project Structure

```text
Robotics_Project2_314605012/
├── README.md
├── docs/
│   └── Robotics_Project2_314605012.pdf
├── Project2_Step1_Calc.m
├── Project2_Step2_Joint.m
├── Project2_Step3_Cartesian.m
└── Project2_Step4_Animation.m
```

> The PDF report is included in `docs/` for explanation, equations, and output examples.

---

## Script Details

### 1. `Project2_Step1_Calc.m`
**Purpose:** Solve inverse kinematics for path points A, B, and C  
**Input:** Homogeneous transformation matrices `TA`, `TB`, `TC`  
**Output:** Joint solutions for each point and the selected continuous branch

Main tasks:

1. Define Stanford arm parameters and convert `d2` from inch to cm
2. Read the given target poses `TA`, `TB`, and `TC`
3. Solve inverse kinematics for each point
4. Generate up to 8 candidate joint solutions per point
5. Select a consistent branch for motion continuity
6. Output the final joint values for later trajectory planning

---

### 2. `Project2_Step2_Joint.m`
**Purpose:** Joint-space trajectory planning  
**Input:** Joint values `qA`, `qB`, `qC` from Step 1  
**Output:** Joint trajectories and 3D end-effector path

Main tasks:

1. Load the joint values of points A, B, and C
2. Set total motion time, sampling interval, and acceleration time
3. Compute segment velocities
4. Generate LSPB trajectories over five motion phases
5. Convert joint trajectories to Cartesian positions using forward kinematics
6. Plot:
   - joint angles
   - angular velocities
   - angular accelerations
   - 3D end-effector path

---

### 3. `Project2_Step3_Cartesian.m`
**Purpose:** Cartesian-space trajectory planning  
**Input:** Cartesian poses of A, B, and C  
**Output:** Cartesian trajectories and corresponding joint angles

Main tasks:

1. Convert `TA`, `TB`, and `TC` into 6D pose vectors `(x, y, z, φ, θ, ψ)`
2. Apply LSPB planning to each Cartesian variable
3. Generate the Cartesian path from A to B to C
4. Solve inverse kinematics for every sampled point on the path
5. Select the closest IK solution to the previous state for continuity
6. Normalize angle jumps near ±180°
7. Plot:
   - Cartesian position
   - Cartesian velocity
   - Cartesian acceleration
   - corresponding joint angles
   - 3D Cartesian path

---

### 4. `Project2_Step4_Animation.m`
**Purpose:** 3D robot animation  
**Input:** Trajectory data generated from Step 2  
**Output:** Animated Stanford arm motion from A to C

Main tasks:

1. Initialize the 3D scene, background, base, and target points
2. Create graphics objects for links, joints, and trail
3. Update robot coordinates frame by frame using the joint trajectory
4. Display live pose information during playback
5. Render a smooth animation with `drawnow limitrate`

---

## Trajectory Planning Method

This project mainly uses **LSPB (Linear Segment with Parabolic Blend)** to generate smooth motion.

The motion is divided into five phases:

1. Initial acceleration
2. Constant-velocity motion from A to B
3. Blend transition near B
4. Constant-velocity motion from B to C
5. Final deceleration

This helps keep velocity continuous and avoids abrupt changes during motion.

---

## Joint Move vs. Cartesian Move

### Joint Move
- Plans motion directly in joint space
- Faster and computationally cheaper
- Produces smooth actuator-friendly motion
- End-effector path is not necessarily a straight line

### Cartesian Move
- Plans motion directly in Cartesian space
- Produces a more controllable end-effector path
- Better for tasks requiring straight-line motion
- Requires inverse kinematics at every sampled point, so computation cost is higher

---

## Singularity Handling

The project also discusses singularity issues and possible handling strategies, including:

- path detouring
- degenerate-solution handling
- damping-based stabilization
- speed reduction near singular configurations

For Cartesian motion, continuity is improved by selecting the IK solution closest to the previous joint state.

---

## Requirements

- MATLAB R2022b or later
- UTF-8 file encoding

---

## How to Run

### Step 1: Inverse kinematics for A, B, C
```matlab
Project2_Step1_Calc
```

### Step 2: Joint-space trajectory planning
```matlab
Project2_Step2_Joint
```

### Step 3: Cartesian-space trajectory planning
```matlab
Project2_Step3_Cartesian
```

### Step 4: Animation
```matlab
Project2_Step4_Animation
```

---

## Outputs

Running the scripts generates results such as:

- selected joint solutions for A, B, and C
- 3D path plots
- joint angle / velocity / acceleration curves
- Cartesian position / velocity / acceleration curves
- corresponding joint-angle plots from IK
- robot arm animation

---

## Report

A detailed report is included here:

- [`docs/Robotics_Project2_314605012.pdf`](docs/Robotics_Project2_314605012.pdf)

The report contains workflow explanations, equations, motion-planning logic, result figures, and a discussion of the advantages and limitations of Joint Move and Cartesian Move.
