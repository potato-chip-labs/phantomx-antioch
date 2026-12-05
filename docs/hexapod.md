# Run the PhantomX hexapod on Antioch

Antioch runs Isaac Sim on a cloud GPU. You submit a named **scenario** from this checkout. Each run gets an ID, a verdict and downloadable artifacts. A **session** is the GPU allocation that can run several scenarios in sequence.

This scenario builds a free-floating, 1.56 kg PhantomX with 19 rigid bodies and 18 driven joints. Each tripod supports the body while the other three legs swing forward. The controller solves for the joint angles that place each foot along its prescribed path. The simulated motors track those angles and foot contact moves the chassis. The same controller can stand, walk backward, and turn. [Model source and simulation assumptions](../so101/hexapod_assets/README.md)

## Evaluated runs

At a 1.2-second gait period the PhantomX walked 0.637 m forward in eight seconds and turned 143.75° in place in a separate trial. The default gait cleared a 12 mm sill. It finished astride the 35 mm sill and stopped at the 70 mm sill during the 11-second tests.

## Submit a run

From this starter checkout, use the Antioch organization and local configuration created during setup. Run the scenario without opening a viewer:

```bash
uv run --no-sync antioch scenario run hexapod_locomotion --no-stream --set task=forward
```

Use the run ID printed by Antioch to inspect checks and save artifacts locally:

```bash
uv run --no-sync antioch scenario show RUN_ID
uv run --no-sync antioch scenario download RUN_ID
```

For evaluations without camera capture, select multiple tasks in one submission:

```bash
uv run --no-sync antioch scenario run hexapod_locomotion --no-stream \
  --set task=stand,forward,reverse,turn_left --set record_video=false
```

The default walking trial runs for eight simulated seconds after a one-second standing settle. `period_s` is the time for a full gait cycle. `duration_s` sets the measured trial length. The 120 Hz physics loop records chassis and link poses and measured and commanded joint positions at 24 Hz in `trajectory.npz`. Positive forward travel follows the chassis heading at the end of the settle. Positive yaw is a left turn. The tracking error is the root-mean-square difference across the 18 joints and all saved samples.

The optional `--set terrain=threshold` places a 12 mm beveled sill ahead of the robot. Use it with the forward task. Its extra checks require the whole robot to start before the near edge and finish beyond the far edge, with its collision bounds between the ends of the sill.

The model uses approximate collision geometry, friction, servo gains and inertias. These trials measure this simulated model on the specified surfaces. They do not establish hardware performance.

## Save a demonstration video

A video run renders an RGB camera at 24 frames per simulated second. On a worker with an H.264 encoder, the download includes an MP4. The evaluated worker exported the original JPEGs as a ZIP. From the checkout, convert the ZIP with local FFmpeg:

```bash
python scripts/encode_hexapod_video.py outputs/RUN_ID/*-frames.zip
```

To reproduce the obstacle comparison, submit three 11-second runs. Each uses the same gait and 60 mm sill footprint. Only the height changes.

```bash
uv run --no-sync antioch scenario run hexapod_locomotion --no-stream \
  --set terrain=threshold --set duration_s=11 --set sill_height_m=0.012,0.035,0.070
```

To reuse a manually allocated GPU, add `--session SESSION_ID` to the scenario commands. Release it after downloading the artifacts with `uv run --no-sync antioch session release SESSION_ID`.

The default gait commands 35 mm of swing-foot clearance. To reproduce the high-step comparison on the 70 mm sill, use the same obstacle and duration with a higher swing path:

```bash
uv run --no-sync antioch scenario run hexapod_locomotion --no-stream \
  --set terrain=threshold --set duration_s=11 --set sill_height_m=0.070 --set swing_clearance_m=0.078
```

Clearance is an open-loop foot target. The scenario records the actual motion and evaluates the same whole-body crossing criteria for both settings.
