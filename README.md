# PhantomX on Antioch

An 18-joint hexapod walks, reverses and turns in NVIDIA Isaac Sim. Ten measured conditions cover flat ground, three obstacle heights, and a higher-step gait.

[Watch the highlights](results/phantomx-highlights.mp4) · [Compare gaits on the 70 mm sill](results/70mm-gait-comparison.mp4) · [Read the evaluation](results/REPORT.md) · [Download the robot](results/model/PhantomX.usdz)

## Run the simulation

Install uv and use an Antioch account with GPU access. From this directory, replace `YOUR_ORGANIZATION_ID` with the organization ID from your Antioch console.

```bash
uv sync --locked
uv run antioch auth login
uv run python scripts/setup_project.py YOUR_ORGANIZATION_ID
uv run antioch scenario run hexapod_locomotion --no-stream --set task=forward
```

The [scenario guide](docs/hexapod.md) covers the other tasks and camera export. Adapted from the [Alloy hackathon starter](https://github.com/antioch-robotics/alloy-hackathon). The [model attribution and license](so101/hexapod_assets/README.md) identify the underlying CAD.
