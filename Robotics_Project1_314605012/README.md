# Stanford Manipulator Kinematics (MATLAB)

This project implements both **inverse kinematics** and **forward kinematics** for a **Stanford-type robot manipulator** in MATLAB.

The project contains two main scripts:

- `robotics_project1_1_314605012.m` — computes joint solutions from a given homogeneous transformation matrix
- `robotics_project1_2_314605012.m` — computes the end-effector pose from given joint variables

The implementation was developed in **MATLAB R2022b** with **UTF-8** encoding.

---

## Overview

This project focuses on the kinematic analysis of a Stanford manipulator using analytical methods.

### Inverse kinematics
Given a target homogeneous transformation matrix

```math
T = \begin{bmatrix} n & o & a & p \\ 0 & 0 & 0 & 1 \end{bmatrix}
```

the inverse kinematics script computes:

- up to **8 branch solutions** for the joint variables
- joint values in the form `(θ1, θ2, d3, θ4, θ5, θ6)`
- whether each solution is **out of the allowed joint range**

### Forward kinematics
Given joint variables `(θ1, θ2, d3, θ4, θ5, θ6)`, the forward kinematics script computes:

- the full homogeneous transformation matrix `T`
- end-effector position `(x, y, z)`
- **ZYZ Euler angles** `(φ, θ, ψ)`

---

## Key Features

- Analytical inverse kinematics for a Stanford-type manipulator
- Forward kinematics based on **DH parameters**
- Enumeration of multiple inverse-kinematics branches
- Joint-range validation for all solutions
- ZYZ Euler angle extraction with singularity handling
- Table-style formatted output in the MATLAB console

---

## Project Structure

```text
stanford-manipulator-kinematics/
├── README.md
├── docs/
│   └── Robotics_Project1_314605012.pdf
├── robotics_project1_1_314605012.m
└── robotics_project1_2_314605012.m
```

> The PDF report is included in `docs/` for reference and explanation.

---

## Script Details

### 1. `robotics_project1_1_314605012.m`
**Purpose:** Inverse kinematics  
**Input:** Homogeneous transformation matrix `T`  
**Output:** Multiple joint solutions and range-check results

Main workflow:

1. Read and validate the input transformation matrix
2. Extract rotation matrix `R` and position vector `p`
3. Check orthogonality and determinant of `R`
4. Solve geometric terms for `θ1`, `θ2`, and `d3`
5. Compute orientation-related variables for `θ4`, `θ5`, and `θ6`
6. Enumerate all branches
7. Check whether each solution violates joint limits
8. Print the results in a formatted table

### 2. `robotics_project1_2_314605012.m`
**Purpose:** Forward kinematics  
**Input:** Joint variables `(θ1, θ2, d3, θ4, θ5, θ6)`  
**Output:** Transformation matrix, Cartesian position, and ZYZ Euler angles

Main workflow:

1. Define allowable joint ranges
2. Read joint inputs and validate them
3. Build the individual DH transformation matrices `A1` to `A6`
4. Multiply them to obtain the final transformation matrix `T`
5. Extract the rotation matrix and position vector
6. Convert the rotation matrix into ZYZ Euler angles
7. Handle singular cases when needed
8. Print the final pose neatly in the MATLAB console

---

## Mathematical Notes

### Inverse kinematics
The inverse kinematics part uses a geometric derivation to solve:

- `θ1` from the wrist-center projection in the `xy` plane
- `d3` from the radial and vertical distance relationship
- `θ2` from the geometric relation between `r`, `pz`, and `d3`
- `θ4`, `θ5`, `θ6` from the orientation decomposition

The method explicitly handles multiple branches, which is why up to **8 valid candidate solutions** can be produced.

### Forward kinematics
The forward kinematics part uses the **Denavit–Hartenberg (DH) formulation**:

```math
T = A_1 A_2 A_3 A_4 A_5 A_6
```

The final rotation matrix is further converted into **ZYZ Euler angles**. Special treatment is included for singular configurations where `sin(θ)` approaches zero.

---

## Requirements

- MATLAB R2022b or later
- UTF-8 file encoding

---

## How to Run

### Run inverse kinematics
Open MATLAB and run:

```matlab
robotics_project1_1_314605012
```

Then enter the `4 × 4` homogeneous transformation matrix as prompted.

### Run forward kinematics
Open MATLAB and run:

```matlab
robotics_project1_2_314605012
```

Then enter the six joint variables one by one as prompted.

---

## Notes

- The third joint `d3` is a **prismatic joint**.
- Angle units are handled in **degrees**.
- The implementation includes **range checking** and **singularity handling**.
- This project is intended for robotics coursework, kinematics practice, and MATLAB-based manipulator analysis.

---

## Report

A detailed report is included here:

- [`docs/Robotics_Project1_314605012.pdf`](docs/Robotics_Project1_314605012.pdf)

If you upload this project to GitHub, keeping the report is fine. It helps explain the derivation, workflow, and output examples.
