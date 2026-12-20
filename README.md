# Stanford Arm Motion Lab

**Can a shorter tool path still violate a joint limit?** This MATLAB study compares two ways to move a six-axis Stanford arm between the same end poses. Both planners round the same intermediate waypoint over one second.

[Interactive replay](#replay-the-motion) · [Kinematics](Robotics_Project1_314605012/README.md) · [Trajectory planning](Robotics_Project2_314605012/README.md) · [Coursework](#coursework)

![The Stanford arm at 0.3 s and the two wrist trajectories. The first out-of-range sample is at 0.768 s.](docs/trajectories.svg)

The Cartesian path is **6.81 cm shorter**. Its fifth joint first appears above 100° at **0.768 s**. Joint interpolation stays within all six position limits, yet the arm loses one independent direction of motion twice [between samples](Robotics_Project2_314605012/README.md#between-samples).

## Replay the motion

Open [`viewer/index.html`](viewer/index.html) locally after cloning or downloading the repository. No server or MATLAB installation is needed for playback.

1. Press **Play** and drag the arm view to orbit.
2. Select **First out-of-range sample** to inspect the Cartesian wrist.
3. Switch to **Joint space** to compare the same instant. The two planners can use different joint configurations for the same tool pose.
4. Under **Between samples**, inspect the wrist alignment, zero extension and exact limit crossing.

## Run the simulation

From the repository root in MATLAB, run the summary, plots or animation independently. The numerical code uses base MATLAB. The original coursework used R2022b and this revision was tested with R2026a.

```matlab
result = run_demo();                           % Both plans, no figures
stanford.plotMotion(result, "joint");          % Position, velocity and acceleration
stanford.animate(result, "cartesian", 0.2);    % One fifth of real time
assertSuccess(runtests("tests"));
```

## How it works

| Stage | Implementation |
| --- | --- |
| [Kinematics](+stanford/inverse.m) | Solve eight analytical branches and verify tool transforms against the [DH model](+stanford/forward.m). |
| [Joint planner](+stanford/waypoints.m) | Select valid waypoint configurations by minimizing normalized joint travel, including legal full turns of the wrist. |
| [Cartesian planner](+stanford/plan.m) | Evaluate all eight continuous branch tracks over 501 samples. Report where the selected track exceeds limits. |
| [Motion analysis](+stanford/audit.m) | Solve for singular poses on the continuous joint curves and check the geometric Jacobian at each event. |
| [Verification](tests) | Check singularities, units, forward/inverse round trips, motion continuity and replay data. |

[Why the Cartesian path cannot stay within the limits](Robotics_Project2_314605012/README.md#why-the-cartesian-path-exceeds-the-limits) · [Reproduce the figures](docs/reproduction.md)

## Coursework

**Chi-En Peng** · Graduate Institute of Robotics, National Yang Ming Chiao Tung University<br>
Robotics · Prof. Kuu-Young Young (楊谷洋)

| Original submission | Score | Material |
| --- | ---: | --- |
| Stanford manipulator kinematics | 100/100 | [Project 1 report](Robotics_Project1_314605012/docs/Robotics_Project1_314605012.pdf) |
| Robot motion planning and animation | 90/100 | [Project 2 report](Robotics_Project2_314605012/docs/Robotics_Project2_314605012.pdf) |
| Homework 1–5 | 100/100 each | [Assignments](Homework/Assignments) · [Solutions](Homework/Solutions) |

The PDFs preserve the submitted work. The revised code corrects wrist orientations and replaces manually copied angles. This is a kinematic simulation. Collision clearance, actuator dynamics and hardware execution are outside its scope.
