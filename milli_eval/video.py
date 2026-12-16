"""MP4s on the simulation clock. One source sample per presentation timestamp."""
from fractions import Fraction
import hashlib
import os
from pathlib import Path
import tempfile

import numpy as np

from .common import require, sha

SECOND = 1_000_000
TIME_BASE = Fraction(1, SECOND)


def preflight():
    try:
        import av
        av.Codec("libx264", "w")
        av.Codec("h264", "r")
    except (ImportError, ValueError) as exc:
        raise RuntimeError("Evaluation videos require PyAV with H.264. Re-run the MILLI installer.") from exc
    return av


def micros(seconds):
    return round(float(seconds) * SECOND)


def rgb_hash(rgb):
    require(isinstance(rgb, np.ndarray) and rgb.dtype == np.uint8 and rgb.ndim == 3
            and rgb.shape[-1] == 3, "expected RGB8")
    return hashlib.sha256(rgb.tobytes()).hexdigest()


def check(path, pts, end, width, height):
    """Decode the entire stream before committing it. PTS are relative to the first request."""
    av = preflight()
    decoded = hashlib.sha256()
    with av.open(str(path), mode="r") as c:
        require(len(c.streams) == len(c.streams.video) == 1, "expected video only")
        s = c.streams.video[0]
        require(s.codec_context.name == "h264" and s.pix_fmt == "yuv420p", "invalid video format")
        s.thread_count = 1
        require(s.start_time == 0 and s.duration is not None and
                micros(s.time_base * s.duration) == end, "MP4 duration mismatch")
        times = []
        for frame in c.decode(s):
            require(frame.width == width and frame.height == height, "incorrect video dimensions")
            times.append(micros(frame.pts * frame.time_base))
            decoded.update(frame.to_ndarray(format="rgb24").tobytes())
        require(pts == times, "decoded frame count or timestamp mismatch")
    return decoded.hexdigest()


def presentation_tail(pts_us, end_us):
    # A command rejected before integration has zero duration. Keep that
    # genuine observation as a single still sample (MP4 requires a duration).
    return 40_000 if pts_us and pts_us[-1] == end_us else 0


def encode(path, pts_us, end_us, frames, *, threads=1):
    """RGB arrays are consumed lazily. Late-starting views carry a playback offset."""
    av = preflight()
    path = Path(path)
    tail = presentation_tail(pts_us, end_us)
    end_us += tail
    require(pts_us and pts_us[0] >= 0 and all(b > a for a, b in zip(pts_us, pts_us[1:] + [end_us])),
            "invalid frame clock")
    offset = pts_us[0]
    pts = [v-offset for v in pts_us]
    end = end_us-offset
    lengths = {a: b-a for a, b in zip(pts, pts[1:] + [end])}
    frames = iter(frames)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, suffix=".partial", delete=False) as f:
        tmp = Path(f.name)
    try:
        settings = {"movflags": "+faststart", "video_track_timescale": str(SECOND),
                    "movie_timescale": str(SECOND)}
        with av.open(str(tmp), mode="w", format="mp4", options=settings) as mux:
            rate = Fraction(SECOND * len(pts), end).limit_denominator(10000)
            stream = mux.add_stream("libx264", rate=rate)
            stream.time_base = stream.codec_context.time_base = TIME_BASE
            stream.codec_context.thread_count = threads
            stream.codec_context.max_b_frames = 0
            stream.codec_context.gop_size = max(1, round(rate))
            stream.options = {"crf": "16", "preset": "fast", "tune": "zerolatency", "bf": "0"}
            stream.pix_fmt = "yuv420p"
            source = []
            for i, t in enumerate(pts):
                rgb = next(frames, None)
                source.append(rgb_hash(rgb))
                if i == 0:
                    h, w = rgb.shape[:2]
                    stream.width, stream.height = w+w%2, h+h%2
                require(rgb.shape == (h, w, 3), "image size changed during recording")
                if h % 2 or w % 2:
                    rgb = np.pad(rgb, ((0, h%2), (0, w%2), (0, 0)), mode="edge")
                frame = av.VideoFrame.from_ndarray(np.ascontiguousarray(rgb), format="rgb24")
                frame.pts, frame.time_base = t, TIME_BASE
                for packet in stream.encode(frame):
                    packet.duration = lengths[packet.pts]
                    mux.mux(packet)
            require(next(frames, None) is None, "more images than timestamps")
            for packet in stream.encode():
                packet.duration = lengths[packet.pts]
                mux.mux(packet)
        decoded = check(tmp, pts, end, w+w%2, h+h%2)
        info = dict(codec="h264", pixel_format="yuv420p", width=w+w%2, height=h+h%2,
                    active_width=w, active_height=h, frames=len(pts), duration_us=end,
                    offset_us=offset, display_tail_us=tail, bytes=tmp.stat().st_size, sha256=sha(tmp),
                    decoded_rgb_sha256=decoded, source_rgb_sha256=source, pts_us=pts)
        os.replace(tmp, path)
        return info
    finally:
        tmp.unlink(missing_ok=True)


def verify_file(path, info, *, decode=True):
    require(path.is_file() and path.stat().st_size == info["bytes"] and sha(path) == info["sha256"],
            f"missing or modified video {path.name}")
    require(info["frames"] == len(info["pts_us"]) == len(info["source_rgb_sha256"]),
            "media index length mismatch")
    if decode:
        # A different SIMD implementation can differ by one RGB unit. The bitstream
        # digest is portable. Decode for timing, coverage, dimensions and corruption.
        check(path, info["pts_us"], info["duration_us"], info["width"], info["height"])
