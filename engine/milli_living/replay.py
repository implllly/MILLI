"""Viewer for saved state traces. No dependency on an agent or a live environment."""
from contextlib import contextmanager
from pathlib import Path
import shutil
import subprocess
import sys
import numpy as np


def review_pose(eye, target, focal_mm=52.):
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    z = eye - target
    z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1.], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    f = float(focal_mm) * 640 / 36.
    return dict(name="review", xyz=eye.tolist(), R=np.stack((x, y, z), axis=1).tolist(),
                K=(f, f, 320., 240.), focus=float(np.linalg.norm(eye - target)))


def read_trace(filename):
    with np.load(Path(filename), allow_pickle=False) as z:
        data = {k: z[k] for k in ("qpos", "time", "actions", "model_sha", "task", "robot", "seed",
                               "version", "command", "hz", "fault")}
        if "contact_profile" in z:
            import json
            data["contact_profile"] = json.loads(str(z["contact_profile"]))
    n = len(data["time"])
    fault, hz = str(data["fault"]), int(data["hz"])
    # A rejected command has a terminal observation, but no integration interval.
    stop = n-1-int(bool(fault))
    if (n < 2 or data["qpos"].ndim != 2 or len(data["qpos"]) != n or
            len(data["actions"]) != n-1 or fault not in ("", "unreachable_pose") or hz <= 0 or
            not np.array_equal(data["time"], np.minimum(np.arange(n), stop)/hz) or
            (fault and not np.array_equal(data["qpos"][-1], data["qpos"][-2])) or
            not all(np.isfinite(data[k]).all() for k in ("qpos", "time", "actions"))):
        raise ValueError("invalid or incomplete episode")
    return data


class Player:
    """An explicitly offline observer. No controls, callbacks, scoring, or step()."""

    def __init__(self, trace, env, view, renderer):
        self.trace, self.renderer = trace, renderer
        self.m, self.rig = env.m, env.rig
        import mujoco as mj
        self.data = mj.MjData(self.m)
        self.view = view
        self.fixed = None
        if view == "review":
            from .director import tripod
            self.fixed = tripod(env, trace["qpos"])

    def frame(self, index):
        import mujoco as mj
        d = self.data
        d.time = float(self.trace["time"][index])
        d.qpos[:] = self.trace["qpos"][index]
        mj.mj_forward(self.m, d)
        camera = self.fixed or self.rig.cameras[self.view].sample(d)
        return self.renderer.frame(d, camera)

    def video(self, dest, fps):
        if type(fps) is not int or not 1 <= fps <= min(60, int(self.trace["hz"])):
            raise ValueError("choose an integer fps at or below the action rate and 60")
        dest = Path(dest)
        if dest.exists():
            raise FileExistsError(dest)
        w = self.renderer.width
        if w % 8:
            raise ValueError("video width must be a multiple of eight")
        t = self.trace["time"]
        n = max(int(t[-1] > 0), round(t[-1]*fps))
        # Every frame corresponds to an integrated state, including both endpoints.
        # No synthesis or interpolation through contact.
        last = len(t)-1-int(bool(str(self.trace["fault"])))
        ids = np.rint(np.linspace(0, last, n+1)).astype(int)
        with movie(dest, w, fps) as append:
            for i, k in enumerate(ids):
                append(self.frame(k))
                if i % 10 == 0 or i == n:
                    print(f"Rendered {i+1}/{len(ids)}", file=sys.stderr, flush=True)
        return dict(view=self.view, frames=len(ids), fps=fps, source_duration=float(t[-1]))


@contextmanager
def play(path, view="review", width=640, samples=12, threads=2):
    from . import task, VERSION
    from .render import Renderer
    trace = read_trace(path)
    if str(trace["version"]) != VERSION:
        raise ValueError("unknown trace version")
    case = task(str(trace["task"]), str(trace["robot"]))
    if view != "review" and view not in case.cameras:
        raise ValueError(f"select review or a mounted view from {case.cameras}")
    env = case.open("proprio", str(trace["command"]), hz=int(trace["hz"]),
                    contact_profile=trace.get("contact_profile"))
    v = None
    try:
        env.prepare(int(trace["seed"]))
        n = len(trace["actions"])
        if (str(trace["model_sha"]) != env.manifest["model_sha"] or
                trace["qpos"].shape != (n+1, env.m.nq) or
                trace["actions"].shape != (n, *env.action_space.shape)):
            raise ValueError("trace and model do not agree")
        v = Renderer(env.m, case.arm, env.scene, width, samples, threads, film=True)
        yield Player(trace, env, view, v)
    finally:
        if v is not None:
            v.close()
        env.close()


@contextmanager
def movie(dest, width, fps):
    """Encode RGB frames. Prefer H.264, with an OpenCV MPEG-4 fallback."""
    import cv2
    import tempfile
    h = width*3//4
    encoder = shutil.which("ffmpeg")
    if encoder:
        probe = subprocess.run([encoder, "-hide_banner", "-encoders"], capture_output=True)
        if b" libx264 " not in probe.stdout:
            encoder = None
    with tempfile.TemporaryDirectory(dir=dest.parent) as folder:
        target = Path(folder)/"video.mp4"
        if encoder:
            command = [encoder, "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                       "-s", f"{width}x{h}", "-r", str(fps), "-i", "-", "-an", "-c:v",
                       "libx264", "-threads", "1", "-preset", "medium", "-crf", "15",
                       "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(target)]
            proc = subprocess.Popen(command, stdin=subprocess.PIPE)
            try:
                yield lambda rgb: proc.stdin.write(np.ascontiguousarray(rgb).tobytes())
            finally:
                try:
                    proc.stdin.close()
                finally:
                    proc.wait()
            if proc.returncode:
                raise OSError("ffmpeg could not encode the replay")
        else:
            writer = cv2.VideoWriter(str(target), cv2.VideoWriter_fourcc(*"mp4v"),
                                     float(fps), (width, h))
            if not writer.isOpened():
                raise OSError("install ffmpeg with libx264 or OpenCV with MPEG-4 encoding")
            try:
                yield lambda rgb: writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            finally:
                writer.release()
        if dest.exists():
            raise FileExistsError(dest)
        target.rename(dest)
