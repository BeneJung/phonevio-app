#!/usr/bin/env python3
"""mock_rosbridge.py - PhoneVIO: ROS 2 bridge, stand-in for rosbridge_server.

Speaks the part of rosbridge protocol v2 the phone's ROSBridgeClient uses and checks it
strictly, as rosbridge_suite (ROS 2) and rclpy would:
  advertise  only the fields op, id, topic, type, latch, queue_size; type "pkg/msg/Type"
             known to ROS 2 Humble; latch true exactly for /tf_static and /map_points
  publish    only after advertise on the same connection; msg must match the ROS 2 Humble
             message definition (rosbags' built-in types, not the phone's schema text):
             every field present and no other, int fields JSON integers in range, float
             fields JSON floats (rclpy rejects an int there), bool, string, fixed arrays of
             the right length, uint8[] as base64 (or a list of ints)
Each message is then built as a Humble message and written in CDR by rosbags, and compared
byte for byte with the reference bag (ros_export) where the bag has the same topic and stamp.
Errors are also sent back as rosbridge "status" ops. With --drop-after N the first
connection is closed after N publishes, to check reconnect, advertise again, latched again.
Real rosbridge_server and ROS 2 are not used. New code.

usage: mock_rosbridge.py --port 19090 --bag ref.mcap [--drop-after 300]
           [--image-hz 10 --imu-hz 200 --pose-hz 30 --path-hz 1] --out summary.json
Stops on SIGINT / SIGTERM and then writes the summary.
"""
import argparse
import asyncio
import base64
import json
import os
import re
import signal
import sys
import time

import numpy as np
from rosbags.typesys import Stores, get_typestore
from rosbags.typesys.store import Nodetype
from websockets.asyncio.server import serve

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_common import EXACT, LATCHED, TOL, TOPICS, Report, compare, limiter, limiter_replay, load_bag  # noqa: E402

TS = get_typestore(Stores.ROS2_HUMBLE)
INT_RANGES = {"int8": (-2**7, 2**7 - 1), "uint8": (0, 2**8 - 1), "byte": (0, 255), "char": (0, 255), "int16": (-2**15, 2**15 - 1),
              "uint16": (0, 2**16 - 1), "int32": (-2**31, 2**31 - 1), "uint32": (0, 2**32 - 1), "int64": (-2**63, 2**63 - 1),
              "uint64": (0, 2**64 - 1)}
NP = {"int8": np.int8, "uint8": np.uint8, "byte": np.uint8, "char": np.uint8, "int16": np.int16, "uint16": np.uint16, "int32": np.int32,
      "uint32": np.uint32, "int64": np.int64, "uint64": np.uint64, "float32": np.float32, "float64": np.float64, "bool": np.bool_}


class Invalid(Exception):
    pass


def base_value(t, v, path):
    if t in INT_RANGES:
        if type(v) is not int:
            raise Invalid(f"{path}: {t} needs a JSON integer, got {type(v).__name__} {v!r}")
        lo, hi = INT_RANGES[t]
        if not lo <= v <= hi:
            raise Invalid(f"{path}: {v} out of range for {t}")
        return v
    if t in ("float32", "float64"):
        if type(v) is not float:
            raise Invalid(f"{path}: {t} needs a JSON float, got {type(v).__name__} {v!r}")
        return v
    if t == "bool":
        if type(v) is not bool:
            raise Invalid(f"{path}: bool needs true/false, got {v!r}")
        return v
    if t in ("string", "wstring"):
        if type(v) is not str:
            raise Invalid(f"{path}: string needed, got {v!r}")
        return v
    raise Invalid(f"{path}: unknown base type {t}")


def build(typename, obj, path="msg"):
    """A rosbags Humble message from rosbridge JSON, checked strictly."""
    if not isinstance(obj, dict):
        raise Invalid(f"{path}: object needed for {typename}")
    _consts, fields = TS.fielddefs[typename]
    names = [n for n, _ in fields]
    if set(obj) != set(names):
        raise Invalid(f"{path}: fields {sorted(obj)} != {typename} {names}")
    kw = {}
    for name, (nt, desc) in fields:
        kw[name] = value(nt, desc, obj[name], f"{path}.{name}")
    return TS.types[typename](**kw)


def value(nt, desc, v, path):
    if nt == Nodetype.BASE:
        return base_value(desc[0], v, path)
    if nt == Nodetype.NAME:
        return build(desc, v, path)
    (snt, sdesc), n = desc
    if snt == Nodetype.BASE and sdesc[0] in ("uint8", "char", "byte"):
        if isinstance(v, str):  # rosbridge decodes base64 for uint8[] / char[]
            try:
                raw = base64.b64decode(v, validate=True)
            except Exception as e:  # noqa: BLE001
                raise Invalid(f"{path}: bad base64 ({e})") from e
            arr = np.frombuffer(raw, dtype=np.uint8).copy()
        elif isinstance(v, list):
            arr = np.array([base_value("uint8", x, f"{path}[]") for x in v], dtype=np.uint8)
        else:
            raise Invalid(f"{path}: uint8[] needs base64 or a list")
        if nt == Nodetype.ARRAY and len(arr) != n:
            raise Invalid(f"{path}: {len(arr)} bytes, array needs {n}")
        return arr
    if not isinstance(v, list):
        raise Invalid(f"{path}: list needed")
    if nt == Nodetype.ARRAY and len(v) != n:
        raise Invalid(f"{path}: {len(v)} values, array needs {n}")
    if nt == Nodetype.SEQUENCE and n and len(v) > n:
        raise Invalid(f"{path}: {len(v)} values, bound {n}")
    if snt == Nodetype.BASE:
        vals = [base_value(sdesc[0], x, f"{path}[{i}]") for i, x in enumerate(v)]
        if sdesc[0] in NP:
            return np.array(vals, dtype=NP[sdesc[0]])
        return vals
    return [value(snt, sdesc, x, f"{path}[{i}]") for i, x in enumerate(x for x in v)]


def stamp_of(topic, msg):
    h = msg.transforms[0].header if topic in ("/tf", "/tf_static") else msg.header
    return h.stamp.sec * 10**9 + h.stamp.nanosec


class Mock:
    def __init__(self, a, bag):
        self.a = a
        self.bag = bag
        self.rep = Report("rosbridge")
        self.conns = []  # per connection: dict
        self.errors = []
        self.received = {t: [] for t in TOPICS}  # (stamp, conn index)
        self.cdr_same = {t: 0 for t in TOPICS}
        self.cdr_diff = {t: [] for t in TOPICS}
        self.cdr_close = {t: 0 for t in TOPICS}
        self.cdr_worst = {t: 0.0 for t in TOPICS}
        self.dropped = False

    async def handler(self, ws):
        idx = len(self.conns)
        c = {"advertised": {}, "publishes": 0, "opened": time.monotonic(), "closed": None, "latched_first": {}, "first_stamp": None,
             "last_stamp": None}
        self.conns.append(c)
        print(f"[rosbridge] connection {idx} from {ws.remote_address}", flush=True)
        try:
            async for text in ws:
                try:
                    await self.op(ws, c, idx, text)
                except Invalid as e:
                    self.errors.append(f"conn {idx}: {e}")
                    await ws.send(json.dumps({"op": "status", "level": "error", "msg": str(e)}))
                if self.a.drop_after and not self.dropped and c["publishes"] >= self.a.drop_after:
                    self.dropped = True
                    print(f"[rosbridge] closing connection {idx} after {c['publishes']} publishes (reconnect test)", flush=True)
                    await ws.close()
                    break
        except Exception as e:  # noqa: BLE001
            print(f"[rosbridge] connection {idx} ended: {e!r}", flush=True)
        c["closed"] = time.monotonic()

    async def op(self, ws, c, idx, text):
        if not isinstance(text, str):
            raise Invalid("binary frame (rosbridge JSON is text)")
        obj = json.loads(text)
        op = obj.get("op")
        if op == "advertise":
            extra = set(obj) - {"op", "id", "topic", "type", "latch", "queue_size"}
            if extra:
                raise Invalid(f"advertise: unknown fields {extra}")
            topic, typ = obj.get("topic"), obj.get("type")
            if not isinstance(topic, str) or not topic.startswith("/"):
                raise Invalid(f"advertise: bad topic {topic!r}")
            if not isinstance(typ, str) or not re.fullmatch(r"\w+/msg/\w+", typ) or typ not in TS.fielddefs:
                raise Invalid(f"advertise: bad or unknown type {typ!r}")
            if TOPICS.get(topic) != typ:
                raise Invalid(f"advertise: {topic} as {typ}, expected {TOPICS.get(topic)}")
            if "latch" in obj and type(obj["latch"]) is not bool:
                raise Invalid("advertise: latch must be a bool")
            if bool(obj.get("latch")) != (topic in LATCHED):
                raise Invalid(f"advertise: latch {obj.get('latch')} for {topic}")
            if "queue_size" in obj and type(obj["queue_size"]) is not int:
                raise Invalid("advertise: queue_size must be an integer")
            if "id" in obj and type(obj["id"]) is not str:
                raise Invalid("advertise: id must be a string")
            c["advertised"][topic] = typ
        elif op == "publish":
            extra = set(obj) - {"op", "id", "topic", "msg", "latch"}
            if extra:
                raise Invalid(f"publish: unknown fields {extra}")
            topic = obj.get("topic")
            if topic not in c["advertised"]:
                raise Invalid(f"publish on {topic!r} before advertise on this connection")
            typ = c["advertised"][topic]
            msg = build(typ, obj.get("msg"))
            s = stamp_of(topic, msg)
            c["publishes"] += 1
            if topic in LATCHED and topic not in c["latched_first"]:
                c["latched_first"][topic] = c["publishes"]
            if topic not in LATCHED:
                c["first_stamp"] = c["first_stamp"] or s
                c["last_stamp"] = s
            self.received[topic].append((s, idx))
            ref = self.bag.get(topic, {}).get(s)
            if topic in EXACT and ref is not None:
                same, diff, ok = compare(TS, typ, topic, bytes(TS.serialize_cdr(msg, typ)), ref)
                self.cdr_worst[topic] = max(self.cdr_worst[topic], diff)
                if same:
                    self.cdr_same[topic] += 1
                elif ok:
                    self.cdr_close[topic] += 1
                else:
                    self.cdr_diff[topic].append(s)
        elif op == "unadvertise":
            c["advertised"].pop(obj.get("topic"), None)
        else:
            raise Invalid(f"unexpected op {op!r}")

    def finish(self):
        rep, a, bag = self.rep, self.a, self.bag
        rep.check(not self.errors, "every op and message valid (fields, JSON types, Humble definitions)",
                  f"{len(self.errors)} errors" + (": " + "; ".join(self.errors[:3]) if self.errors else ""))
        rep.check(len(self.conns) >= 1, "client connected", f"{len(self.conns)} connection(s)")
        for i, c in enumerate(self.conns):
            rep.check(set(c["advertised"]) == set(TOPICS),
                      f"connection {i}: all 8 topics advertised", ", ".join(sorted(c["advertised"])))
            rep.check(c["latched_first"].get("/tf_static") is not None, f"connection {i}: /tf_static sent on this connection",
                      f"as publish #{c['latched_first'].get('/tf_static')}")
        if a.drop_after:
            rep.check(len(self.conns) >= 2, "reconnected after the server closed the connection", f"{len(self.conns)} connections")
        # Which messages arrived: those the limits let through, minus the reconnect gap.
        img = sorted(bag["/camera/image/compressed"])
        gap = None
        if len(self.conns) >= 2 and self.conns[0]["last_stamp"] and self.conns[1]["first_stamp"]:
            gap = (self.conns[0]["last_stamp"], self.conns[1]["first_stamp"])
        slack = (gap[0] - 500_000_000, gap[1] + 500_000_000) if gap else None
        img_sent, img_busy, _, img_extra = limiter_replay(img, a.image_hz, {s for s, _ in self.received["/camera/image/compressed"]}, slack)
        rep.check(not img_extra and len(img_busy) <= max(2, 0.02 * len(img_sent)),
                  "images: the rate limit's choice, apart from a few busy-encoder drops",
                  f"{len(img_sent)} sent, {len(img_busy)} busy drops, {len(img_extra)} not allowed")
        exp = {"/camera/image/compressed": img_sent, "/imu": limiter(bag["/imu"], a.imu_hz),
               "/pose": limiter(sorted(bag.get("/pose", {})), a.pose_hz)}
        exp["/camera/camera_info"] = exp["/camera/image/compressed"]
        exp["/tf"] = exp["/pose"]
        exp["/path"] = limiter(exp["/pose"], a.path_hz)
        for t, e in exp.items():
            got = sorted({s for s, _ in self.received[t]})
            dup = len(self.received[t]) - len(got)
            missing = sorted(set(e) - set(got))
            extra = sorted(set(got) - set(e))
            in_gap = [s for s in missing if gap and gap[0] - 500_000_000 <= s <= gap[1] + 500_000_000]
            ok = not extra and dup == 0 and len(in_gap) == len(missing)
            rep.check(ok, f"{t}: the rate-limited messages arrived (missing only in the reconnect gap)",
                      f"{len(got)} received, {len(e)} expected, {len(missing)} missing ({len(in_gap)} in the gap), {len(extra)} extra")
        for t in EXACT:
            if t in exp or t in LATCHED:
                n = self.cdr_same[t] + self.cdr_close[t] + len(self.cdr_diff[t])
                if t in LATCHED and t not in bag:
                    continue
                what = "equals the bag" + (f" (bytes, or values within {TOL[t]:g})" if t in TOL else " byte for byte")
                if t == "/camera/camera_info":
                    what += " (shrunk images: the bag's intrinsics scaled, within 1e-9)"
                rep.check(n > 0 and not self.cdr_diff[t], f"{t}: JSON -> Humble message -> CDR (rosbags) {what}",
                          f"{self.cdr_same[t]}/{n} byte-equal, largest difference {self.cdr_worst[t]:.2e}")
        if gap:
            print(f"[rosbridge] reconnect gap in message time: {(gap[1] - gap[0]) / 1e9:.2f} s", flush=True)


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=19090)
    ap.add_argument("--bag", required=True)
    ap.add_argument("--drop-after", type=int, default=0)
    ap.add_argument("--image-hz", type=float, default=10)
    ap.add_argument("--imu-hz", type=float, default=200)
    ap.add_argument("--pose-hz", type=float, default=30)
    ap.add_argument("--path-hz", type=float, default=1)
    ap.add_argument("--out")
    a = ap.parse_args()
    m = Mock(a, load_bag(a.bag))
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)
    async with serve(m.handler, "127.0.0.1", a.port, max_size=None):
        print(f"[rosbridge] mock listening on {a.port}", flush=True)
        await stop.wait()
    m.finish()
    if a.out:
        m.rep.save(a.out, {"counts": {t: len(v) for t, v in m.received.items()}, "connections": len(m.conns)})
    print(f"[rosbridge] {'ALL PASSED' if m.rep.ok else 'SOME FAILED'}", flush=True)
    return 0 if m.rep.ok else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
