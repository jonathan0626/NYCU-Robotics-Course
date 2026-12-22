# Project 1 · Stanford arm kinematics

[Overview](../README.md) · [Original report](docs/Robotics_Project1_314605012.pdf) · [Trajectory planning](../Robotics_Project2_314605012/README.md)

A six-axis Stanford arm has five revolute joints and one prismatic joint. The solver returns all eight analytical branch rows, with a separate flag for each row's position limits.

## Try a round trip

Run from the repository root. Project 1 uses inches. The shared model defaults to centimetres, so the example specifies the unit explicitly.

```matlab
m = stanford.model('in');
q = [30, 40, 12, -20, 35, 70];
[T, origins] = stanford.forward(q, m);
[Q, valid, labels] = stanford.inverse(T, m);
disp([labels, string(valid)]);
for i = 1:size(Q,1)
    assert(norm(stanford.forward(Q(i,:), m) - T, 'fro') < 1e-9);
end
```

`T` is the base-to-tool transform. Its columns store the three tool axes and the translation. `origins` is a 3 × 7 array containing the base and all six frame origins. The final three wrist axes intersect at the tool origin.

## Model conventions

The [forward solver](../+stanford/forward.m) uses standard Denavit–Hartenberg transforms. All link lengths $a_i$ are zero. Rotations use degrees, and linear offsets follow [the selected model](../+stanford/model.m).

| Axis | Variable | Twist α | Offset d in inches | Position bounds |
| --- | --- | ---: | ---: | ---: |
| 1 | θ₁ | −90° | 0 | ±160° |
| 2 | θ₂ | 90° | 6.375 | ±125° |
| 3 | d₃ | 0° | variable | ±30 in |
| 4 | θ₄ | −90° | 0 | ±140° |
| 5 | θ₅ | 90° | 0 | ±100° |
| 6 | θ₆ | 0° | 0 | ±260° |

For axis 3 the DH rotation is fixed at zero. The course model explicitly allows signed extension. The same arm in centimetres has $d_2 = 16.1925$ and $|d_3| \leq 76.2$.

## Inverse kinematics

For tool position $(x,y,z)$ the signed radial projection and prismatic extension satisfy

```math
r = \pm\sqrt{x^2+y^2-d_2^2}, \qquad
d_3 = \pm\sqrt{r^2+z^2}.
```

[The inverse solver](../+stanford/inverse.m) combines both signs of each quantity with both wrist bends. Positive signs come first, with the wrist sign varying fastest. It removes the first three rotations from the target orientation before decomposing the remaining wrist rotation into ZYZ angles.

- A negative radial radicand outside roundoff tolerance raises `stanford:Unreachable`. A malformed rotation or transform also raises an error.
- At a wrist pole the solver fixes θ₄ to zero and recovers the coupled rotation in θ₆. Some branch rows then coincide.
- The [range check](../+stanford/withinLimits.m) applies to the returned representatives. At a singularity, other angle decompositions may exist.

### Zero extension

When $d_3=0$, the shoulder angle can change without moving the tool origin. The first four rows keep $\theta_2=0$. If that would exceed the wrist bend limit, the four otherwise duplicate rows aim the slide along the tool Z axis projected into the shoulder plane, within the ±125° shoulder bounds. The solver then recomputes the wrist angles for the same tool orientation.

For example, a downward tool can require 180° of wrist bend with a neutral shoulder. Tilting the shoulder by 125° reduces the required bend to 55°, within the ±100° wrist limit.

```matlab
T = stanford.forward([0, 125, 0, 0, 55, 0]);
[Q, valid] = stanford.inverse(T);
disp(Q(valid,:))
```

## Batch solutions and the geometric Jacobian

The same functions also work with a stack of target transforms. Branch rows keep their order across all pages.

```matlab
route = stanford.waypoints();
[Q, valid] = stanford.inverse(route.targets, route.model);  % 8 × 6 × 3 and 8 × 3
[T, origins, J] = stanford.forward(route.q(1,:), route.model);
twist = J * [0; 0; 1; 0; 0; 0];  % A 1 cm/s slide command
```

Requesting a third output computes the geometric Jacobian from the same six DH frames. It maps five revolute rates in **radians per second** and one linear rate in model units per second to base-frame tool velocity followed by angular velocity. The input joint **positions** remain in degrees and model units.

The [Jacobian tests](../tests/testJacobian.m) check every column against finite differences in both unit systems. [Project 2](../Robotics_Project2_314605012/README.md#between-samples) uses its rank to identify loss of mobility.

## Original entry points

Run either function in this folder with no arguments for interactive input. Both also accept numeric values and restore the MATLAB path on exit.

| Entry point | Numeric call |
| --- | --- |
| [Inverse](robotics_project1_1_314605012.m) | `[Q, valid, labels] = robotics_project1_1_314605012(T)` |
| [Forward](robotics_project1_2_314605012.m) | `[T, pose] = robotics_project1_2_314605012(q)` |

`pose` contains XYZ in inches followed by ZYZ angles in degrees. The interactive forward entry point checks position limits. The lower-level forward function also evaluates out-of-range configurations for diagnostics.
