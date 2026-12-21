# Reproducing the results

[Overview](../README.md) · [Kinematics](../Robotics_Project1_314605012/README.md) · [Motion planning](../Robotics_Project2_314605012/README.md)

## Numerical checks

In MATLAB, set the current folder to the repository root. The numerical tests and summary run without creating figures.

```matlab
result = run_demo();
tests = runtests('tests');
assertSuccess(tests);
```

| Suite | Checks |
| --- | --- |
| [Kinematics](../tests/testKinematics.m) | DH reference poses, centimetres versus inches, 32 seeded round trips over eight branches, singularities, malformed inputs and the original interfaces |
| [Motion](../tests/testMotion.m) | Target transforms, branch choice, continuity, phase boundaries, off-grid sampling, limit crossings and all Cartesian pose residuals |
| [Jacobian](../tests/testJacobian.m) | Base-frame linear and angular rates against finite differences, including both extension signs |
| [Motion analysis](../tests/testAudit.m) | Batched IK versus individual poses, invalid pages, analytic event times and rank at the neighboring samples |
| [Artifacts](../tests/testArtifacts.m) | Original project functions and agreement between the MATLAB plan and the exported frames |
| [Offline viewer](../tests/viewer.test.js) | Projection of every frame, joint-limit flags, orbit, replay clock and mode switching using Node.js and a DOM stub |

The animation and plots can be inspected separately with `run_demo('plots')` and `run_demo('animate')`. The projection draws the base, shoulder and wrist origin. The final three axes meet at the wrist in the DH model. The colored tool axes show orientation.

## Regenerate the viewer and chart

1. Run `export_viewer()` in MATLAB after changing the model or trajectory. It writes [viewer/samples.js](../viewer/samples.js) from the production solver.
2. Run the commands below from the repository root with Node.js 18 or later. They use only built-in modules.
3. Open `build/stanford-arm.html` locally to review the single-file version, or use [viewer/index.html](../viewer/index.html) with its neighboring files.

```sh
node tests/viewer.test.js
node tools/render.js
node tools/bundle.js
```

[The CI workflow](../.github/workflows/verify.yml) checks the solver against the exported samples and regenerates the README chart to detect drift.

## Reading the data

Both motion records share the same time vector. Each row contains one sample. Linear quantities use centimetres and revolute joints use degrees. The displayed path lengths sum the distances between consecutive tool positions.

| MATLAB field | Meaning |
| --- | --- |
| `result.q` | Three joint-space interpolation knots after branch and wrist-turn selection |
| `result.joint.q`, `result.cartesian.q` | Six joint values for each sample |
| `xyz`, `shoulder`, `rotation` | Tool position, shoulder position and 3 × 3 tool rotation from forward kinematics |
| `velocity`, `acceleration` | Joint derivatives in joint mode, XYZ derivatives in Cartesian mode |
| `inLimits`, `excess` | Per-sample validity and per-axis amounts outside the model bounds |
| `result.cartesian.requested` | Target XYZ and ZYZ before solving inverse kinematics |
| `result.cartesian.branchCounts` | Out-of-range sample counts for each of the eight tracks |

The viewer receives regular samples rounded to six decimal places. Its `axes` field contains each rotation matrix flattened column by column. It uses the full-precision solver's validity flags.

For each event, `stanford.audit(result)` evaluates both paths at the exact event time. The `other` field holds the second plan’s pose, including its own Jacobian rank. Switching plans preserves the clock, the selected axis and the tool separation even between samples. Only the plan where the event occurs carries its label.

Dragging the slider selects a regular 2 ms sample. Stepping also visits each computed event on the selected path. At an event, the clock and chart use the event time while the slider thumb stays on the nearest sample. **Pause at events** stops playback at the first event crossed since the last frame. Leaving the tab pauses replay. All comparisons refer to this coursework model and these targets.
