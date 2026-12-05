"""Floating-base PhantomX locomotion on level ground, measured after a standing settle."""

from pathlib import Path
from uuid import uuid4

import antioch
import numpy as np

from so101.hexapod_gait import CLEARANCE, DOFS, TASKS, targets
from so101.hexapod_terrain import add_sill, collision_bound_corners, sill_metrics

HZ = 120
FPS = 24


def floor_marks(stage):
    """Non-colliding scale marks every 25 cm and two lane lines for depth cues."""
    from pxr import Gf, UsdGeom

    for i in range(-8, 9):
        mark = UsdGeom.Cube.Define(stage, f"/World/Track/Mark_{i + 8:02d}")
        mark.CreateSizeAttr(1)
        mark.AddTranslateOp().Set((i / 4, 0, 0.0002))
        mark.AddScaleOp().Set((0.004, 1.6, 0.0004))
        mark.CreateDisplayColorAttr([Gf.Vec3f(0.29, 0.34, 0.37)])
    for i, y in enumerate((-0.4, 0.4)):
        mark = UsdGeom.Cube.Define(stage, f"/World/Track/Lane_{i}")
        mark.CreateSizeAttr(1)
        mark.AddTranslateOp().Set((0, y, 0.0005))
        mark.AddScaleOp().Set((4, 0.009, 0.0004))
        mark.CreateDisplayColorAttr([Gf.Vec3f(0.83, 0.50, 0.12)])


def metrics(task, times, poses, q, commands):
    positions = poses[:, :3]
    x, y, z, w = poses[:, 3:].T
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (x**2 + y**2), -1, 1)))
    yaw = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2)))
    # Project into the heading at the end of the warm-up.
    delta = positions[:, :2] - positions[0, :2]
    forward = delta @ [np.cos(yaw[0]), np.sin(yaw[0])]
    lateral = delta @ [-np.sin(yaw[0]), np.cos(yaw[0])]
    duration = times[-1] - times[0]
    result = {
        "task": task,
        "samples": len(times),
        "duration_s": float(duration),
        "forward_m": float(forward[-1]),
        "forward_speed_m_s": float(forward[-1] / duration),
        "lateral_m": float(lateral[-1]),
        "max_abs_lateral_m": float(np.abs(lateral).max()),
        "max_xy_drift_m": float(np.linalg.norm(delta, axis=1).max()),
        "yaw_change_deg": float(np.degrees(yaw[-1] - yaw[0])),
        "min_base_height_m": float(positions[:, 2].min()),
        "max_tilt_deg": float(tilt.max()),
        "joint_tracking_rmse_rad": float(np.sqrt(np.mean((commands - q) ** 2))),
    }
    checks = {
        "upright throughout (tilt under 30 deg)": result["max_tilt_deg"] < 30,
        "body supported (height above 0.09 m)": result["min_base_height_m"] > 0.09,
        "joints track (RMSE below 0.30 rad)": result["joint_tracking_rmse_rad"] < 0.3,
    }
    if task == "stand":
        checks["holds position (drift under 0.02 m)"] = result["max_xy_drift_m"] < 0.02
    elif task == "turn_left":
        checks["turns left (mean yaw rate above 3 deg/s)"] = result["yaw_change_deg"] > 3 * duration
        checks["turn center drift under 0.15 m"] = result["max_xy_drift_m"] < 0.15
    else:
        sign = 1 if task == "forward" else -1
        checks["walks in commanded direction (over 0.02 m/s)"] = sign * result["forward_speed_m_s"] > 0.02
        checks["stays in lane (lateral error under 0.10 m)"] = result["max_abs_lateral_m"] < 0.1
    return result, checks


@antioch.scenario(
    tags=["hexapod", "locomotion"],
    capture=False,
    config=antioch.SimulationConfig(physics_dt=1 / HZ, render_dt=1 / HZ, viewport_updates=True),
)
def hexapod_locomotion(
    run: antioch.ScenarioRun,
    task: str = "forward",
    period_s: float = antioch.param(1.2, ge=0.5, le=3),
    duration_s: float = antioch.param(8.0, ge=1, le=30),
    record_video: bool = True,
    terrain: str = "flat",
    sill_height_m: float = antioch.param(0.012, ge=0.005, le=0.10),
    swing_clearance_m: float = antioch.param(CLEARANCE, ge=0.005, le=0.09),
    debug_stalls: bool = False,
) -> None:
    print(f"Entering hexapod_locomotion: task={task}, terrain={terrain}", flush=True)
    import faulthandler

    if debug_stalls:
        faulthandler.dump_traceback_later(45, repeat=True)
    try:
        _evaluate(run, task, period_s, duration_s, record_video, terrain, sill_height_m, swing_clearance_m)
    finally:
        if debug_stalls:
            faulthandler.cancel_dump_traceback_later()


def _evaluate(run, task, period_s, duration_s, record_video, terrain, sill_height_m, swing_clearance_m):
    from isaacsim.core.experimental.prims import Articulation
    from pxr import UsdLux

    from so101.hexapod_assets.model import add_hexapod
    from so101.hexapod_video import SceneCamera

    if task not in TASKS:
        raise ValueError(f"task must be one of {TASKS}")
    if terrain not in ("flat", "threshold") or (terrain == "threshold" and task != "forward"):
        raise ValueError("terrain must be flat, or threshold with the forward task")
    stage, world = antioch.stage(), antioch.world()
    world.scene.add_ground_plane(color=np.array([0.055, 0.068, 0.076]))
    floor_marks(stage)
    if terrain == "threshold":
        add_sill(stage, sill_height_m)
    UsdLux.DomeLight.Define(stage, "/World/Sky").CreateIntensityAttr(450)
    light = UsdLux.DistantLight.Define(stage, "/World/Key")
    light.CreateIntensityAttr(900)
    light.AddRotateXYZOp().Set((35, -35, 0))
    print("Building PhantomX model", flush=True)
    base_path = add_hexapod(stage, path="/World/Hexapod", height=0.18)
    print("Model authored; resetting physics", flush=True)
    world.reset()
    print("World reset; initializing articulation", flush=True)
    robot = Articulation(base_path)
    names = list(robot.dof_names)
    if len(names) != 18 or set(names) != set(DOFS):
        raise RuntimeError(f"expected 18 named PhantomX joints, found {names}")
    indices = [names.index(name) for name in DOFS]
    # Isaac Sim 6.0.1 exposes measured per-link transforms on this existing tensor
    # view. Request a measured state first so the lazy tensor handle is initialized.
    robot.get_dof_positions()
    body = robot._physics_articulation_view
    print(f"Tensor views ready ({body.count} articulation, {body.max_links} links)", flush=True)
    link_names = list(robot.link_names)
    base = link_names.index(Path(base_path).name)
    direction = {"forward": 1, "reverse": -1}.get(task, 0)
    # Frame the complete expected sweep in a fixed view; lane marks remain a world-space ruler.
    travel = abs(direction) * 0.096 * duration_s / period_s
    mid_x = direction * travel / 2
    view_scale = max(0.69, (travel + 0.70) / 1.58)
    camera = None
    if record_video:
        print("Initializing RGB camera", flush=True)
        camera = SceneCamera(
            stage,
            eye=(mid_x + 0.25 * view_scale, -1.30 * view_scale, 0.10 + 0.78 * view_scale),
            target=(mid_x, 0, 0.10),
            fps=FPS,
        )
    print("Starting standing settle", flush=True)
    target = targets("stand", 0, period_s)
    robot.set_dof_position_targets([target.tolist()], dof_indices=indices)
    for tick in range(HZ):
        world.step(render=camera is not None and tick % (HZ // FPS) == 0)
    print(f"Settle complete; running {task} on {terrain}", flush=True)
    times, poses, measured, commanded = [], [], [], []
    ticks = round(duration_s * FPS) * (HZ // FPS)
    for tick in range(ticks + 1):
        if tick % (HZ // FPS) == 0:
            run.raise_if_cancelled()
            times.append(tick / HZ)
            # The pinned experimental Articulation uses Warp; np.asarray also handles NumPy tensors.
            link_poses = body.get_link_transforms()
            if hasattr(link_poses, "numpy"):
                link_poses = link_poses.numpy()
            poses.append(np.asarray(link_poses).reshape(body.count, body.max_links, 7)[0].copy())
            measured.append(robot.get_dof_positions().numpy()[0, indices].copy())
            commanded.append(target.copy())
            if camera is not None and tick:
                camera.capture()
        if tick < ticks:
            target = targets(task, (tick + 1) / HZ, period_s, swing_clearance_m)
            robot.set_dof_position_targets([target.tolist()], dof_indices=indices)
            world.step(render=camera is not None and (tick + 1) % (HZ // FPS) == 0)
    print(f"Completed {len(times)} measured samples; saving artifacts", flush=True)
    times, poses, measured, commanded = map(np.asarray, (times, poses, measured, commanded))
    output = Path("outputs") / f"hexapod-{task}-{uuid4().hex}"
    output.mkdir(parents=True)
    trace = output / "trajectory.npz"
    np.savez_compressed(
        trace,
        time_s=times,
        link_poses_xyzw=poses,
        link_names=link_names,
        dof_names=DOFS,
        measured_rad=measured,
        target_rad=commanded,
        task=task,
        terrain=terrain,
        swing_clearance_m=swing_clearance_m,
        sill_height_m=sill_height_m if terrain == "threshold" else 0.0,
        period_s=period_s,
    )
    run.add_artifact(
        trace, name=trace.name, description="World-frame PhysX link poses and measured/target joints"
    )
    result, checks = metrics(task, times, poses[:, base], measured, commanded)
    result["swing_clearance_m"] = swing_clearance_m
    if terrain == "threshold":
        obstacle_result, obstacle_checks = sill_metrics(
            poses, collision_bound_corners(stage, link_names), sill_height_m
        )
        result.update(obstacle_result)
        checks.update(obstacle_checks)
    run.add_results(
        {"model": "PhantomX", "dofs": len(names), "period_s": period_s, "terrain": terrain, **result}
    )
    for name, passed in checks.items():
        run.check(name, bool(passed))
    if camera is not None:
        print("Exporting RGB capture", flush=True)
        camera.export(run, output, task)
        expected_frames = ticks // (HZ // FPS)
        run.check(
            "every scheduled RGB frame exported",
            camera.frames == camera.samples == expected_frames,
            detail=f"{camera.frames} valid frames from {camera.samples} captures, {expected_frames} expected",
        )
    print("Hexapod evaluation complete", flush=True)
