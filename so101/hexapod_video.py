"""Capture an Isaac RGB camera at the scenario's simulation-time sample points."""

import logging
import shutil
import subprocess
import tempfile
import zipfile
from pathlib import Path

import numpy as np

_LOG = logging.getLogger(__name__)


class SceneCamera:
    """Store rendered frames until the scenario is ready to publish its artifacts."""

    def __init__(self, stage, eye, target, fps=24, size=(960, 540)):
        from pxr import Gf, UsdGeom

        self.fps = fps
        self.size = size
        self.frames = 0
        self.samples = 0
        self._tmp = tempfile.TemporaryDirectory(prefix="hexapod-frames-")
        self._rgb = None
        self._product = None
        path = "/World/HexapodDemoCamera"
        self._camera = UsdGeom.Camera.Define(stage, path)
        self._camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 30))
        self._camera.CreateFocalLengthAttr(21.0)
        self._camera.CreateHorizontalApertureAttr(24.0)
        self._pose = UsdGeom.Xformable(self._camera).MakeMatrixXform()
        self.look_at(eye, target)
        try:
            import omni.replicator.core as rep

            self._product = rep.create.render_product(path, size, force_new=True, name="HexapodDemo")
            self._rgb = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu", do_array_copy=True)
            self._rgb.attach([self._product])
        except Exception:  # noqa: BLE001 - Kit camera exceptions vary by engine image.
            self._rgb = None
            _LOG.exception("Could not initialize the Isaac demo camera")

    def look_at(self, eye, target):
        """Position the camera in world coordinates; eye and target use metres."""
        from pxr import Gf

        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
        self._pose.Set(view.GetInverse())

    def capture(self):
        """Call once after rendering each sampled simulation step."""
        from PIL import Image

        self.samples += 1
        if self._rgb is None:
            return
        try:
            raw = self._rgb.get_data()
            if isinstance(raw, dict):
                raw = raw["data"]
            frame = np.asarray(raw)
            if frame.ndim != 3 or frame.shape[:2] != self.size[::-1] or frame.shape[2] < 3:
                return
            rgb = frame[:, :, :3]
            if not rgb.any():
                return
            Image.fromarray(rgb).save(Path(self._tmp.name) / f"{self.frames:06d}.jpg", quality=92)
            self.frames += 1
        except Exception:  # noqa: BLE001 - Kit camera exceptions vary by engine image.
            # Preserve the measurements if an engine's camera readback fails.
            _LOG.exception("Isaac demo camera readback failed")
            self._rgb.detach([self._product])
            self._rgb = None

    def export(self, run, directory, name):
        """Attach a browser-playable MP4; retain JPEGs if the engine lacks an encoder."""
        try:
            self._export(run, Path(directory), name)
        finally:
            if self._rgb is not None:
                self._rgb.detach([self._product])
            if self._product is not None:
                self._product.destroy()
            self._tmp.cleanup()

    def _export(self, run, directory, name):
        run.add_results({"camera_frames": self.frames, "camera_samples": self.samples, "camera_fps": self.fps})
        if not self.frames:
            return
        directory.mkdir(parents=True, exist_ok=True)
        folder = Path(self._tmp.name)
        mp4 = directory / f"{name}.mp4"
        if shutil.which("ffmpeg"):
            result = subprocess.run(
                [
                    "ffmpeg", "-y", "-hide_banner", "-loglevel", "error",
                    "-framerate", str(self.fps), "-i", str(folder / "%06d.jpg"),
                    "-c:v", "libx264", "-threads", "2", "-preset", "veryfast", "-crf", "19",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(mp4),
                ],
                check=False,
            )
            if result.returncode == 0:
                run.add_artifact(mp4, name=mp4.name, content_type="video/mp4", description="Isaac RGB camera")
                return
        archive = directory / f"{name}-frames.zip"
        with zipfile.ZipFile(archive, "w") as frames:
            for image in sorted(folder.glob("*.jpg")):
                frames.write(image, image.name)
        run.add_artifact(archive, name=archive.name, description=f"Isaac camera JPEGs at {self.fps} fps")
