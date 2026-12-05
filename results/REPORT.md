# PhantomX hexapod evaluation

The 18-joint PhantomX walked forward and backward, turned in place and crossed a 12 mm sill in Antioch Isaac Sim. Seven of ten evaluated conditions passed. Each row is one run for its stated condition. All obstacle trials used the same 11-second deadline and 60 mm sill footprint.

## Demonstrations

[Watch the 27-second highlights](phantomx-highlights.mp4) · [Compare the two gaits on the 70 mm sill](70mm-gait-comparison.mp4)

The highlight video shows forward walking, reverse walking, turning and the obstacle comparison. The individual clips use the cloud simulation’s native RGB camera at 960 × 540 and 24 frames per simulated second. Each camera run saved every expected frame.

## Measured results

| Condition | Time (s) | Forward travel (m) | Max sideways travel (cm) | Heading change (°) | Peak tilt (°) | Verdict |
|---|---:|---:|---:|---:|---:|---|
| Stand | 8 | 0.000 | 0.00 | 0.00 | 0.02 | Passed |
| Walk forward, 1.80 s cycle | 8 | 0.415 | 0.71 | -1.03 | 0.30 | Passed |
| Walk forward, 1.20 s cycle | 8 | 0.637 | 1.23 | -0.91 | 0.29 | Passed |
| Walk forward, 0.75 s cycle | 8 | 1.039 | 2.83 | -1.66 | 0.27 | Passed |
| Walk backward | 8 | -0.637 | 0.66 | 0.82 | 0.29 | Passed |
| Turn left | 8 | -0.003 | 0.36 | 143.75 | 0.45 | Passed |
| 12 mm sill | 11 | 0.851 | 5.56 | -5.01 | 1.44 | Passed |
| 35 mm sill | 11 | 0.347 | 2.91 | 11.70 | 4.97 | Failed |
| 70 mm sill | 11 | 0.080 | 0.58 | -2.56 | 0.82 | Failed |
| 70 mm sill, high-step gait | 11 | 0.664 | 11.63 | 14.15 | 10.17 | Failed |

The standing chassis drifted at most 2.84 μm in the horizontal plane. The left turn reached 143.75° with 5.51 mm of chassis drift. On flat ground the three gait periods produced mean forward speeds of 0.052, 0.080 and 0.130 m/s. Faster cycling increased joint tracking error from 0.017 to 0.034 rad RMS.

The 12 mm sill trial ended with all of the robot’s collision bounds at least 0.213 m past the far edge. At 35 mm the robot advanced 0.347 m and finished astride the sill. At 70 mm the default gait traveled 0.080 m and failed the required forward speed and crossing checks.

A second trial on the same 70 mm sill changed only commanded swing clearance, from 35 to 78 mm. Forward travel reached 0.664 m. Peak sideways travel reached 0.116 m against a 0.100 m limit, and the conservative rear collision bound ended 0.047 m short of clearing the far edge. The 78 mm setting was selected in a separate proxy simulation before the Antioch comparison.

![Chassis travel measured from the simulated body](chassis-motion.png)

## How to interpret the checks

The controller alternates two three-leg support groups. It solves joint angles for a prescribed foot path and sends motor targets at 120 Hz. The floating chassis moves through contact with the floor or obstacle. The controller uses a fixed gait and has no terrain sensor.

After a one-second settling period, Isaac recorded all 19 body poses and 18 measured and commanded joint angles at 24 Hz. Forward and sideways travel use the chassis heading at the end of settling. The evaluation independently recomputed travel, heading, tilt and tracking error from these traces.

All tasks require body height above 9 cm, tilt below 30° and aggregate joint tracking error below 0.30 rad RMS at sampled instants. Straight walking additionally requires mean speed above 0.02 m/s in the commanded direction and peak sideways travel below 10 cm. For a crossing, the oriented bounds of every physical collider must start before the near edge, end past the far edge and stay between the ends of the sill. A failed crossing identifies the outcome at this speed and deadline.

The PhantomX uses CAD geometry from HumaRobotics, an assigned mass of 1.56 kg, and approximate collision shapes, motor dynamics and friction. These are single-condition simulation results. Performance on real hardware, other surfaces or randomized starts has not been measured.

## Files

- [Full numerical results](evaluation.csv)
- [Standalone robot](model/PhantomX.usdz) and [source, license and model assumptions](model/README.md)
- Each trial directory contains its configuration and checks in `run.json` and the measured states in `trajectory.npz`.
