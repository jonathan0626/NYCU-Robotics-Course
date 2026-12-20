# Project 2 · Joint and Cartesian motion

[Overview](../README.md) · [Original report](docs/Robotics_Project2_314605012.pdf) · [Kinematics](../Robotics_Project1_314605012/README.md)

Both planners use the same target transforms, a one-second schedule and a 2 ms sample interval. They differ in how they interpolate motion and choose inverse kinematics branches.

![The joint-space and Cartesian tool paths and the corresponding wrist angles over one second.](../docs/trajectories.svg)

## Targets and timing

| Target | XYZ (cm) | ZYZ (degrees) | In-limit IK branch rows |
| --- | --- | --- | --- |
| A | 15, 25, 35 | 0, 90, 90 | 1, 5, 6 |
| B | 10, 15, 20 | 0, 0, −90 | 2, 5 |
| C | −10, 30, −15 | 0, 0, 90 | 3, 8 |

[The blend function](../+stanford/blend.m) integrates linear velocity ramps. Both modes accelerate for 0.2 s, coast until 0.4 s, blend until 0.6 s, coast until 0.8 s and decelerate to rest. Velocity is continuous. Acceleration changes at phase boundaries.

**B is a via point.** It marks the intersection of the two constant-velocity tangents. Rounding that corner means the path normally misses B. At 0.5 s the Cartesian tool position is [9.0625, 16.5625, 18.7500] cm.

## Choosing joint configurations

**Joint space.** [Waypoint selection](../+stanford/waypoints.m) evaluates in-limit IK candidates, including equivalent full turns on axis 6. It minimizes the sum of squared changes between knots after dividing each joint by its allowed travel. The selected rows are 1, 2 and 8. Interpolating those coordinates moves the prismatic joint through zero.

**Cartesian space.** [The planner](../+stanford/plan.m) interpolates XYZ and the course's ZYZ coordinates. It uses the signed half-turns in the table, solves IK at each sample and unwraps revolute angles along each branch. It ranks whole tracks by out-of-limit sample count, normalized squared excess, then normalized squared travel. Branch 5 has the fewest violating samples. This preserves a continuous diagnostic trajectory for this example. Euler interpolation is coordinate-dependent.

| Measurement | Joint space | Cartesian |
| --- | ---: | ---: |
| Sampled tool path length | 67.567 cm | 60.761 cm |
| Closest sampled distance to B | 0.549 cm | 1.531 cm |
| Samples within position limits | 501 / 501 | 384 / 501 |
| First sampled violation | None | 0.768 s |
| Maximum fifth-axis excess | 0° | 18.909° |

## Why the Cartesian path exceeds the limits

Every legal start configuration has positive $d_3$. Every legal end configuration has negative $d_3$. A continuous in-limit solution would have to pass through $d_3=0$.

The arm geometry gives $d_3^2=x^2+y^2+z^2-d_2^2$. Zero extension requires both $z=0$ and a horizontal radius of 16.1925 cm. The Cartesian path crosses $z=0$ once, on its second constant-velocity segment. There, $(x,y)=(-10/7,165/7)$ cm and its radius is about 23.615 cm. A continuous solution cannot change the sign of $d_3$ on that path.

This explains the difference between a correct tool pose and a realizable motion within the specified bounds. The Cartesian replay keeps its actual joint angles visible. It never clips the wrist or jumps to a different branch to mask the excess.

## Between samples

![Two rank-five poses on the joint path and one rank-six limit crossing on the Cartesian path, each bracketed by two recorded samples.](../docs/events.svg)

Dark dots are the regular 2 ms samples. The colored dots show poses computed directly on the motion curves. Each panel uses its own vertical scale and a dashed line at the indicated joint value.

- **0.392767 s, joint path.** At zero wrist bend, axes 4 and 6 align. The Jacobian has rank five.
- **0.663777 s, joint path.** The prismatic extension passes through zero and the wrist origin coincides with the shoulder. Rank drops to five again. Both neighboring samples have full rank at each event.
- **0.767652 s, Cartesian path.** The wrist reaches its positive travel limit with rank six. The next recorded point at 0.768 s exceeds that limit.

For this DH convention the geometric Jacobian determinant, with revolute rates in radians per second, factors as

```math
\det J = d_3^2 \sin(\theta_2) \sin(\theta_5).
```

The squared extension factor touches zero without changing sign. Checking just the determinant signs at sample times misses the event. [The analysis](../+stanford/audit.m) solves each relevant joint coordinate separately on the five linear or quadratic segments. For the Cartesian wrist it brackets the first sampled violation and refines the crossing on the original inverse kinematics branch. This check is specific to the course trajectory.

## Reproduce the comparison

From the repository root, use the shared result for plots and playback.

```matlab
motion = stanford.plan();
events = stanford.audit(motion);
disp(struct2table(events));
stanford.plotMotion(motion, 'cartesian');
stanford.animate(motion, 'joint', 0.25);
first = find(~motion.cartesian.inLimits, 1);
disp([motion.t(first), motion.cartesian.q(first,:)]);
```

The original function names also work from this folder.

| Function | Output |
| --- | --- |
| [Project2_Step1_Calc](Project2_Step1_Calc.m) | All IK candidates and selected joint knots |
| [Project2_Step2_Joint](Project2_Step2_Joint.m) | Joint positions, rates, accelerations and FK tool path |
| [Project2_Step3_Cartesian](Project2_Step3_Cartesian.m) | Tool path, XYZ derivatives, IK joints and limit flags |
| [Project2_Step4_Animation](Project2_Step4_Animation.m) | Animated arm with tool axes, trail and numerical feedback |

Steps 2 and 3 accept `false` to suppress plotting. Step 4 accepts the mode and playback speed. Each function computes its own inputs. The original report remains unchanged, including the figures from the submitted implementation.
