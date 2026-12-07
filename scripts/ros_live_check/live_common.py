"""live_common.py - PhoneVIO: ROS 2 bridge, live check helpers.

Shared by foxglove_check.py and mock_rosbridge.py: the reference bag written by ros_export
(the offline part of the bridge, checked on its own), a copy of the live rate limiter
(ROSLivePublisher.swift, ROSRateLimiter) to know which messages must arrive, and a small
pass/fail report. New code.
"""
import dataclasses
import json
from collections import defaultdict

import numpy as np

from mcap.reader import make_reader

TOPICS = {
    "/camera/image/compressed": "sensor_msgs/msg/CompressedImage",
    "/camera/camera_info": "sensor_msgs/msg/CameraInfo",
    "/imu": "sensor_msgs/msg/Imu",
    "/pose": "geometry_msgs/msg/PoseStamped",
    "/tf": "tf2_msgs/msg/TFMessage",
    "/path": "nav_msgs/msg/Path",
    "/tf_static": "tf2_msgs/msg/TFMessage",
    "/map_points": "sensor_msgs/msg/PointCloud2",
}
LATCHED = {"/tf_static", "/map_points"}
# Topics compared with the bag (same stamp): CDR byte for byte, or values within TOL[topic].
EXACT = ["/imu", "/pose", "/tf", "/camera/camera_info", "/tf_static", "/map_points"]
# The bag export multiplies monocular poses by an identity extrinsic, which renormalises the
# quaternion (RigidTransform.init): last-bit differences.
TOL = {"/pose": 1e-12, "/tf": 1e-12}


def max_diff(a, b):
    """Largest absolute difference between two decoded messages (inf if they differ otherwise)."""
    if dataclasses.is_dataclass(a):
        if type(a).__name__ != type(b).__name__:
            return float("inf")
        return max([max_diff(getattr(a, f.name), getattr(b, f.name)) for f in dataclasses.fields(a)] + [0.0])
    if isinstance(a, np.ndarray):
        if a.shape != b.shape:
            return float("inf")
        if a.dtype.kind in "fiub":
            return float(np.max(np.abs(a.astype(np.float64) - b.astype(np.float64)))) if a.size else 0.0
    if isinstance(a, (list, tuple)):
        if len(a) != len(b):
            return float("inf")
        return max([max_diff(x, y) for x, y in zip(a, b)] + [0.0])
    if isinstance(a, float) or isinstance(b, float):
        return abs(float(a) - float(b))
    return 0.0 if a == b else float("inf")


def scaled_camera_info(m, f):
    """CameraInfo for images shrunk by the whole factor f (box filter, as ROSLivePublisher):
    focal lengths / f, centre (c + 0.5) / f - 0.5."""
    k = np.array(m.k, dtype=np.float64)
    p = np.array(m.p, dtype=np.float64)
    for arr, (fx, fy, cx, cy) in ((k, (0, 4, 2, 5)), (p, (0, 5, 2, 6))):
        arr[fx] /= f
        arr[fy] /= f
        arr[cx] = arr[cx] / f + (0.5 / f - 0.5)
        arr[cy] = arr[cy] / f + (0.5 / f - 0.5)
    return dataclasses.replace(m, width=m.width // f, height=m.height // f, k=k, p=p)


def compare(ts, typename, topic, live_cdr, ref_cdr):
    """(byte equal, max value difference, within tolerance). A CameraInfo of shrunk images is
    compared with the bag's, scaled, within 1e-9."""
    if live_cdr == ref_cdr:
        return True, 0.0, True
    live = ts.deserialize_cdr(live_cdr, typename)
    ref = ts.deserialize_cdr(ref_cdr, typename)
    tol = TOL.get(topic, 0.0)
    if topic == "/camera/camera_info" and 0 < live.width < ref.width:
        ref = scaled_camera_info(ref, ref.width // live.width)
        tol = 1e-9
    d = max_diff(live, ref)
    return False, d, d <= tol


def load_bag(path):
    """topic -> {log time ns: CDR bytes}."""
    out = defaultdict(dict)
    with open(path, "rb") as f:
        for _schema, channel, message in make_reader(f).iter_messages():
            out[channel.topic][message.log_time] = bytes(message.data)
    return out


def limiter(stamps, max_hz):
    """The stamps ROSRateLimiter lets through (same integer arithmetic)."""
    if max_hz <= 0:
        return []
    if max_hz == float("inf"):
        return sorted(stamps)
    period = int(1e9 / max_hz)
    tol = period // 10
    due = None
    out = []
    for ns in sorted(stamps):
        if due is not None:
            if ns < due - period - 1_000_000_000:
                due = None
            elif ns < due - tol:
                continue
        due = max(due if due is not None else ns, ns - tol) + period
        out.append(ns)
    return out


def limiter_replay(stamps, max_hz, received, lost=None):
    """Replays ROSRateLimiter over `stamps` against what was `received`. A stamp the limiter
    would pass but that did not arrive is either lost (inside `lost` = (from, to) ns: it used up
    its slot, as when a sink was disconnected) or "busy" (the publisher was still encoding the
    previous image: it did not use up a slot). Returns (passed, busy, lost, extra): passed =
    the stamps the publisher sent by this model, extra = received stamps the limiter forbids."""
    period = int(1e9 / max_hz)
    tol = period // 10
    rec = set(received)
    due = None
    passed, busy, gone, extra = [], [], [], []
    for ns in sorted(stamps):
        if due is not None and ns < due - period - 1_000_000_000:
            due = None
        allowed = due is None or ns >= due - tol
        if not allowed:
            if ns in rec:
                extra.append(ns)
            continue
        if ns not in rec and not (lost and lost[0] <= ns <= lost[1]):
            busy.append(ns)
            continue
        if ns not in rec:
            gone.append(ns)
        due = max(due if due is not None else ns, ns - tol) + period
        passed.append(ns)
    extra += sorted(rec - set(stamps))
    return passed, busy, gone, extra


def rate_ok(stamps, max_hz):
    """(ok, text): consecutive gaps >= 0.8 / max_hz and long-run rate <= max_hz."""
    s = sorted(stamps)
    if len(s) < 2 or max_hz == float("inf"):
        return True, f"{len(s)} messages"
    gaps = [b - a for a, b in zip(s, s[1:])]
    min_gap = min(gaps) / 1e9
    span = (s[-1] - s[0]) / 1e9
    mean = (len(s) - 1) / span if span > 0 else float("inf")
    # ROSRateLimiter: message k comes at least k periods minus 1/10 period after the first.
    period = int(1e9 / max_hz)
    ok = min_gap >= 0.8 / max_hz - 1e-9 and (len(s) - 1) * period <= (s[-1] - s[0]) + period // 10
    return ok, f"{len(s)} msgs, mean {mean:.2f} Hz, min gap {min_gap * 1000:.1f} ms (limit {max_hz} Hz)"


class Report:
    def __init__(self, name):
        self.name = name
        self.items = []

    def check(self, ok, what, detail=""):
        self.items.append({"ok": bool(ok), "check": what, "detail": detail})
        print(f"[{self.name}] {'PASS' if ok else 'FAIL'}  {what}" + (f"  ({detail})" if detail else ""), flush=True)
        return ok

    @property
    def ok(self):
        return all(i["ok"] for i in self.items)

    def save(self, path, extra=None):
        with open(path, "w") as f:
            json.dump({"name": self.name, "ok": self.ok, "checks": self.items, **(extra or {})}, f, indent=1)
