"""Encode the ordered JPEGs exported by a hexapod scenario into a silent H.264 MP4."""

import argparse
import json
import shutil
import subprocess
import tempfile
import zipfile
from pathlib import Path


def encode(archive, fps):
    suffix = "-frames.zip"
    if not archive.name.endswith(suffix):
        raise ValueError(f"expected an archive named <trial>{suffix}")
    output = archive.with_name(archive.name.removesuffix(suffix) + ".mp4")
    with zipfile.ZipFile(archive) as frames, tempfile.TemporaryDirectory(dir=output.parent) as directory:
        names = sorted(frames.namelist())
        if not names or names != [f"{i:06d}.jpg" for i in range(len(names))]:
            raise ValueError(f"{archive} does not contain a contiguous JPEG sequence starting at 000000")
        result = Path(directory) / output.name
        command = [
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "image2pipe", "-framerate", str(fps),
            "-vcodec", "mjpeg", "-i", "pipe:0", "-an", "-c:v", "libx264", "-threads", "3",
            "-preset", "veryfast", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(result),
        ]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
            for name in names:
                with frames.open(name) as source:
                    shutil.copyfileobj(source, process.stdin)
            process.stdin.close()
            if process.wait() != 0:
                raise RuntimeError(f"ffmpeg failed to encode {archive}")
        result.replace(output)
    print(f"{output} ({len(names)} frames at {fps} fps)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archives", nargs="+", type=Path, metavar="TRIAL-frames.zip")
    parser.add_argument("--fps", type=float, help="defaults to the camera_fps result, or 24")
    args = parser.parse_args()
    for archive in args.archives:
        if args.fps is None:
            report = archive.with_name("run.json")
            results = json.loads(report.read_text()).get("results", {}) if report.is_file() else {}
            fps = results.get("camera_fps", 24)
        else:
            fps = args.fps
        if not 0 < fps <= 240:
            parser.error("expected an FPS between 0 and 240")
        encode(archive, fps)


if __name__ == "__main__":
    main()
