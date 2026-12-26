![Stanford Arm Motion Lab — joint-space and Cartesian trajectories with inverse kinematics in MATLAB](docs/cover.png)

<p align="center">
  <a href="https://jonathan0626.github.io/NYCU-Robotics-Course/"><img src="./docs/images/demo.svg" width="232" alt="Explore the Stanford arm in 3D"></a>
  <br>
  <sub>Drag to orbit the arm and compare both paths at the same instant.</sub>
</p>

<p align="center">
  <a href="#replay-the-motion"><strong>Replay guide</strong></a> &nbsp;·&nbsp;
  <a href="Robotics_Project1_314605012/README.md">Kinematics</a> &nbsp;·&nbsp;
  <a href="Robotics_Project2_314605012/README.md">Trajectory planning</a> &nbsp;·&nbsp;
  <a href="#coursework">Coursework</a>
</p>

## A shorter path exceeds the wrist limit

Both planners move the tool between the same poses in one second, rounding the same waypoint. The Cartesian path is **6.81 cm shorter**, but joint 5 exceeds its 100° limit in **117 of 501 samples**.

| Planner | Tool path | Samples within limits |
| --- | ---: | ---: |
| Joint space | 67.567 cm | 501 / 501 |
| Cartesian | 60.761 cm | 384 / 501 |

![The Stanford arm at 0.3 s alongside the tool paths and joint 5 angles for both planners.](docs/trajectories.svg)

The joint-space path stays within all six position limits. It still passes through [two singular poses](Robotics_Project2_314605012/README.md#between-samples) between the regular 2 ms samples. At each pose the arm loses one independent direction of motion.

## Replay the motion

Open [Motion Lab](https://jonathan0626.github.io/NYCU-Robotics-Course/) and drag the arm to change the viewpoint. Select a joint to compare its position across both trajectories. **Tool separation** shows how far apart the two tool positions are at the selected time.

<a href="https://jonathan0626.github.io/NYCU-Robotics-Course/">
  <picture>
    <source media="(max-width: 520px)" srcset="./docs/images/lab-mobile.webp">
    <img src="./docs/images/lab.webp" width="100%" alt="The Stanford arm with both tool trajectories, the time slider and joint positions">
  </picture>
</a>

1. Enable **Pause at events** and press **Play**. The joint-space replay stops at each singularity. Drag to orbit the arm and press **Play** to continue.
2. Select **Wrist limit** under **Between samples**. At **0.767652 s**, the Cartesian wrist reaches 100°. Switch to **Joint space** at that same instant to see a wrist angle of −48.0°. The tool positions are **8.65 cm** apart.
3. Switch back to **Cartesian** and press **Next pose** to reach the first out-of-range sample at **0.768 s**.

Drag horizontally on the joint plot to scrub through the recorded samples. The shaded areas beyond the dashed lines mark angles outside the joint limits. Use the buttons beside the slider or focus it and press **←** and **→** to step through samples and computed events in time order.

For offline use, open [`viewer/index.html`](viewer/index.html) locally. Running `node tools/bundle.js` builds the portable file `build/stanford-arm.html` and the public site in `build/pages/`. Playback requires no MATLAB installation.

## Run the simulation

Run these commands from the repository root in base MATLAB. The original coursework used R2022b. This revision was tested with R2026a.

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

The PDFs preserve the submitted work. The revised code corrects wrist orientations and replaces manually copied angles.

> [!NOTE]
> This kinematic simulation does not evaluate collision clearance, actuator dynamics or hardware execution.
