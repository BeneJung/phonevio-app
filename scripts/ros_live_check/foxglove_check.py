#!/usr/bin/env python3
"""foxglove_check.py - PhoneVIO: ROS 2 bridge, check of the live Foxglove WebSocket server.

Connects to the server of ros_live_replay (FoxgloveServer.swift) as four clients at once,
as Foxglove would, and checks the protocol and every message:
  full     subscribes to everything before the replay starts; checks serverInfo, advertise,
           that exactly the messages the rate limits let through arrive, that they decode
           (mcap-ros2-support with the advertised schema, and rosbags' own ROS 2 Humble
           types), that CDR equals the reference bag byte for byte (imu, pose, tf,
           camera_info, tf_static, map_points), images against the PNGs, paths, rates, time.
  partial  subscribes to /imu and /tf_static, unsubscribes /imu after 100 messages (no more
           may come), sends an unsupported op and a bad subscribe (status replies expected).
  late     joins mid-replay; must get the latched /tf_static and /map_points at once.
  slow     subscribes to images and IMU and stops reading; the others must not suffer.
New code.

usage: foxglove_check.py --url ws://127.0.0.1:18765 --bag ref.mcap --recording <euroc dir>
           [--image-hz 10 --imu-hz 200 --pose-hz 30 --path-hz 1 --map-hz 0.5 --map-every 2]
           [--late-after 5] [--out summary.json]
"""
import argparse
import asyncio
import io
import json
import math
import os
import struct
import sys
import time

import numpy as np
from mcap.records import Schema
from mcap_ros2.decoder import DecoderFactory
from PIL import Image
from rosbags.typesys import Stores, get_typestore
from websockets.asyncio.client import connect

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_common import EXACT, TOL, TOPICS, Report, compare, limiter, limiter_replay, load_bag, rate_ok  # noqa: E402

SUB = "foxglove.websocket.v1"


async def open_ws(url, **kw):
    for _ in range(300):
        try:
            return await connect(url, subprotocols=[SUB], max_size=None, **kw)
        except OSError:
            await asyncio.sleep(0.1)
    raise RuntimeError("server not reachable")


async def hello(ws, rep, who):
    """serverInfo then advertise; returns {topic: channel}."""
    info = json.loads(await ws.recv())
    adv = json.loads(await ws.recv())
    if who == "full":
        rep.check(ws.subprotocol == SUB, "subprotocol foxglove.websocket.v1 chosen", str(ws.subprotocol))
        rep.check(info.get("op") == "serverInfo" and isinstance(info.get("name"), str) and "time" in info.get("capabilities", [])
                  and isinstance(info.get("sessionId"), str), "serverInfo fields", json.dumps(info)[:160])
        ok = adv.get("op") == "advertise" and len(adv.get("channels", [])) == len(TOPICS)
        for c in adv.get("channels", []):
            ok &= (c.get("encoding") == "cdr" and c.get("schemaEncoding") == "ros2msg" and isinstance(c.get("id"), int)
                   and TOPICS.get(c.get("topic")) == c.get("schemaName") and isinstance(c.get("schema"), str))
        rep.check(ok, "advertise: 8 channels, cdr / ros2msg, schema names", ", ".join(c["topic"] for c in adv.get("channels", [])))
    return {c["topic"]: c for c in adv["channels"]}


def parse_binary(m):
    if m[0] == 1:
        sid, ts = struct.unpack_from("<IQ", m, 1)
        return ("msg", sid, ts, bytes(m[13:]))
    if m[0] == 2:
        return ("time", struct.unpack_from("<Q", m, 1)[0])
    return ("unknown", m[0])


class State:
    def __init__(self):
        self.full_started = asyncio.Event()
        self.done = asyncio.Event()


async def client_full(a, rep, st, out):
    ws = await open_ws(a.url)
    chans = await hello(ws, rep, "full")
    subs = {}
    for i, (topic, c) in enumerate(chans.items()):
        subs[100 + i] = topic
    await ws.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": sid, "channelId": chans[t]["id"]} for sid, t in subs.items()]}))
    got = {t: [] for t in TOPICS}
    times = []
    other = []
    try:
        async for m in ws:
            if isinstance(m, str):
                other.append(m)
                continue
            p = parse_binary(m)
            if p[0] == "msg":
                got[subs[p[1]]].append((p[2], p[3]))
                st.full_started.set()
            elif p[0] == "time":
                times.append(p[1])
    except Exception as e:  # noqa: BLE001
        out["full_end"] = repr(e)
    out["full"] = {"got": got, "times": times, "other": other, "chans": chans}


async def client_partial(a, rep, st, out):
    ws = await open_ws(a.url)
    chans = await hello(ws, rep, "partial")
    await ws.send(json.dumps({"op": "subscribe", "subscriptions": [
        {"id": 7, "channelId": chans["/imu"]["id"]}, {"id": 8, "channelId": chans["/tf_static"]["id"]}]}))
    await ws.send(json.dumps({"op": "getParameters", "parameterNames": [], "id": "x"}))
    await ws.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": 9, "channelId": 999}]}))
    imu = 0
    after = 0
    tf_static = 0
    statuses = []
    unsub_at = None
    try:
        async for m in ws:
            if isinstance(m, str):
                statuses.append(json.loads(m))
                continue
            p = parse_binary(m)
            if p[0] != "msg":
                continue
            if p[1] == 8:
                tf_static += 1
            elif p[1] == 7:
                imu += 1
                if unsub_at is not None and time.monotonic() - unsub_at > 1.0:
                    after += 1
                if imu == 100 and unsub_at is None:
                    await ws.send(json.dumps({"op": "unsubscribe", "subscriptionIds": [7]}))
                    unsub_at = time.monotonic()
    except Exception:  # noqa: BLE001
        pass
    levels = sorted((s.get("op"), s.get("level")) for s in statuses)
    rep.check(("status", 1) in levels and ("status", 2) in levels, "unsupported op -> warning status, bad channel -> error status",
              "; ".join(s.get("message", "") for s in statuses))
    rep.check(tf_static == 1, "partial client: /tf_static once", str(tf_static))
    rep.check(unsub_at is not None and after == 0, "partial client: no /imu more than 1 s after unsubscribe",
              f"{imu} received, {after} late")


async def client_late(a, rep, st, out, bag):
    await st.full_started.wait()
    await asyncio.sleep(a.late_after)
    ws = await open_ws(a.url)
    chans = await hello(ws, rep, "late")
    t_sub = time.monotonic()
    await ws.send(json.dumps({"op": "subscribe", "subscriptions": [
        {"id": 1, "channelId": chans["/tf_static"]["id"]}, {"id": 2, "channelId": chans["/map_points"]["id"]},
        {"id": 3, "channelId": chans["/pose"]["id"]}]}))
    first = {}
    poses = 0
    try:
        async for m in ws:
            if isinstance(m, str):
                continue
            p = parse_binary(m)
            if p[0] != "msg":
                continue
            if p[1] in (1, 2) and p[1] not in first:
                first[p[1]] = (time.monotonic() - t_sub, p[2], p[3])
            if p[1] == 3:
                poses += 1
    except Exception:  # noqa: BLE001
        pass
    ok = 1 in first and first[1][0] < 1.0
    rep.check(ok and bag["/tf_static"].get(first[1][1]) == first[1][2], "late client: latched /tf_static at once, equal to the bag",
              f"after {first[1][0] * 1000:.0f} ms" if 1 in first else "missing")
    if "/map_points" in bag:
        ok = 2 in first and first[2][0] < 1.0
        same = False
        if ok:
            ts = get_typestore(Stores.ROS2_HUMBLE)
            live = ts.deserialize_cdr(first[2][2], "sensor_msgs/msg/PointCloud2")
            ref = ts.deserialize_cdr(next(iter(bag["/map_points"].values())), "sensor_msgs/msg/PointCloud2")
            same = bytes(live.data) == bytes(ref.data) and live.width == ref.width
        rep.check(ok and same, "late client: latched /map_points at once, points equal the bag",
                  f"after {first[2][0] * 1000:.0f} ms" if 2 in first else "missing")
    rep.check(poses > 0, "late client: /pose flows after joining", str(poses))


async def client_slow(a, rep, st, out):
    ws = await open_ws(a.url, max_queue=1, ping_interval=None)
    chans = await hello(ws, rep, "slow")
    await ws.send(json.dumps({"op": "subscribe", "subscriptions": [
        {"id": 1, "channelId": chans["/camera/image/compressed"]["id"]}, {"id": 2, "channelId": chans["/imu"]["id"]}]}))
    await st.done.wait()  # do not read until the full client is finished
    n = 0
    try:
        while True:
            await asyncio.wait_for(ws.recv(), 2)
            n += 1
    except Exception:  # noqa: BLE001
        pass
    out["slow_received"] = n


def check_full(a, rep, out, bag):
    got = out["full"]["got"]
    times = out["full"]["times"]
    chans = out["full"]["chans"]
    ts = get_typestore(Stores.ROS2_HUMBLE)
    factory = DecoderFactory()
    dec = {t: factory.decoder_for("cdr", Schema(id=c["id"], name=c["schemaName"], encoding="ros2msg", data=c["schema"].encode()))
           for t, c in chans.items()}

    t0 = min(bag["/tf_static"])
    t_end = max(max(bag[t]) for t in ("/imu", "/camera/image/compressed", "/pose") if bag.get(t))
    img_stamps = sorted(bag["/camera/image/compressed"])
    pose_stamps = sorted(bag.get("/pose", {}))
    # Images: the rate limit, except frames dropped while the previous one was still being
    # encoded ("busy"; they do not use up a slot, so they shift the phase).
    img_sent, img_busy, _, img_extra = limiter_replay(img_stamps, a.image_hz, [s for s, _ in got["/camera/image/compressed"]])
    rep.check(not img_extra and len(img_busy) <= max(2, 0.02 * len(img_sent)),
              "images: the rate limit's choice, apart from a few busy-encoder drops",
              f"{len(img_sent)} sent, {len(img_busy)} busy drops, {len(img_extra)} not allowed")
    out["image_busy"] = len(img_busy)
    exp = {
        "/camera/image/compressed": img_sent,
        "/imu": limiter(bag["/imu"], a.imu_hz),
        "/pose": limiter(pose_stamps, a.pose_hz),
        "/tf_static": [t0],
    }
    exp["/camera/camera_info"] = exp["/camera/image/compressed"]
    exp["/tf"] = exp["/pose"]
    exp["/path"] = limiter(exp["/pose"], a.path_hz)
    if "/map_points" in bag:
        ev = list(range(t0, t_end + 1, int(a.map_every * 1e9)))
        exp["/map_points"] = limiter(ev, a.map_hz)
    hz = {"/camera/image/compressed": a.image_hz, "/camera/camera_info": a.image_hz, "/imu": a.imu_hz, "/pose": a.pose_hz,
          "/tf": a.pose_hz, "/path": a.path_hz, "/map_points": a.map_hz}

    for t, e in exp.items():
        stamps = [s for s, _ in got[t]]
        rep.check(stamps == sorted(stamps) and stamps == e, f"{t}: exactly the messages the rate limit lets through, in order",
                  f"{len(stamps)} received, {len(e)} expected, missing {len(set(e) - set(stamps))}, extra {len(set(stamps) - set(e))}")
        if t in hz:
            ok, txt = rate_ok(stamps, hz[t])
            rep.check(ok, f"{t}: rate within limit", txt)

    # Every message decodes with both decoders, and the header stamp equals the log time.
    bad = []
    n = 0
    for t, msgs in got.items():
        for s, data in msgs:
            n += 1
            try:
                m1 = dec[t](data)
                m2 = ts.deserialize_cdr(data, TOPICS[t])
                h1 = m1.transforms[0].header if t in ("/tf", "/tf_static") else m1.header
                h2 = m2.transforms[0].header if t in ("/tf", "/tf_static") else m2.header
                st1 = h1.stamp.sec * 10**9 + h1.stamp.nanosec
                st2 = h2.stamp.sec * 10**9 + h2.stamp.nanosec
                if not (st1 == st2 == s and h1.frame_id == h2.frame_id):
                    bad.append((t, s, "stamp/frame"))
            except Exception as e:  # noqa: BLE001
                bad.append((t, s, repr(e)))
    rep.check(not bad, "all messages decode (mcap-ros2-support with the advertised schema, rosbags Humble types); stamp = log time",
              f"{n} messages" + (f", bad: {bad[:3]}" if bad else ""))

    # Byte equality with the reference bag.
    for t in EXACT:
        if t not in exp:
            continue
        pairs = [(s, d) for s, d in got[t] if s in bag[t]]
        res = [compare(ts, TOPICS[t], t, d, bag[t][s]) for s, d in pairs]
        same = sum(1 for r in res if r[0])
        worst = max([r[1] for r in res] + [0.0])
        need = len(got[t]) if t != "/map_points" else 1
        what = "CDR equals the bag byte for byte" + (f" or values within {TOL[t]:g}" if t in TOL else "")
        if t == "/camera/camera_info":
            what += " (shrunk images: the bag's intrinsics scaled, within 1e-9)"
        rep.check(len(pairs) >= need and all(r[2] for r in res), f"{t}: {what}",
                  f"{same}/{len(pairs)} byte-equal, largest difference {worst:.2e}")

    # Images against the PNGs.
    worst = (math.inf, 0)
    sizes = []
    shrink = set()
    fmt_ok = True
    for s, data in got["/camera/image/compressed"]:
        m = ts.deserialize_cdr(data, TOPICS["/camera/image/compressed"])
        fmt_ok &= m.format == "mono8; jpeg compressed mono8" and m.header.frame_id == "camera_optical_frame"
        sizes.append(len(m.data))
        im = Image.open(io.BytesIO(bytes(m.data)))
        live = np.asarray(im, dtype=np.float64)
        src = np.asarray(Image.open(os.path.join(a.recording, "mav0", "cam0", "data", f"{s}.png")), dtype=np.int64)
        f = src.shape[1] // live.shape[1]
        if f > 1:  # shrunk by the publisher: box mean over f x f, rounded as in ROSLivePublisher.shrink
            h, w = src.shape[0] // f, src.shape[1] // f
            src = (src[:h * f, :w * f].reshape(h, f, w, f).sum(axis=(1, 3)) + f * f // 2) // (f * f)
            shrink.add(f)
        src = src.astype(np.float64)
        if im.mode != "L" or live.shape != src.shape:
            fmt_ok = False
            continue
        mse = np.mean((live - src) ** 2)
        psnr = 10 * math.log10(255**2 / mse) if mse > 0 else math.inf
        worst = min(worst, (psnr, np.max(np.abs(live - src))))
    rep.check(fmt_ok and worst[0] > a.min_psnr, f"images: grey JPEG, format string, frame, same size as the PNG, PSNR > {a.min_psnr:g} dB",
              f"worst PSNR {worst[0]:.1f} dB, max error {worst[1]:.0f}, mean JPEG {np.mean(sizes) / 1024:.1f} KiB"
              + (f", shrunk by {sorted(shrink)} (compared with the box-filtered PNG)" if shrink else ""))

    # Paths: poses are earlier /pose messages, end at the path's stamp, and only grow.
    poses = {s: ts.deserialize_cdr(d, TOPICS["/pose"]) for s, d in got["/pose"]}
    ok = True
    last_len = 0
    for s, d in got["/path"]:
        p = ts.deserialize_cdr(d, TOPICS["/path"])
        st = [q.header.stamp.sec * 10**9 + q.header.stamp.nanosec for q in p.poses]
        ok &= st == sorted(st) and st[-1] == s and len(st) >= last_len and p.header.frame_id == "map"
        for q, k in zip(p.poses, st):
            r = poses.get(k)
            ok &= r is not None and q.pose.position.x == r.pose.position.x and q.pose.orientation.w == r.pose.orientation.w
        last_len = len(st)
    rep.check(ok and got["/path"], "/path: poses are earlier /pose messages, end at its stamp, grow", f"{len(got['/path'])} paths, last {last_len} poses")

    # Time messages.
    rep.check(len(times) > 0 and times == sorted(times) and times[0] >= t0 and times[-1] <= t_end,
              "time (opcode 2): present, never goes back, within the data", f"{len(times)} time messages")
    rep.check(not out["full"]["other"], "full client: no status messages", "; ".join(out["full"]["other"])[:200])


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="ws://127.0.0.1:18765")
    ap.add_argument("--bag", required=True)
    ap.add_argument("--recording", required=True, help="EuRoC folder holding mav0")
    ap.add_argument("--image-hz", type=float, default=10)
    ap.add_argument("--imu-hz", type=float, default=200)
    ap.add_argument("--pose-hz", type=float, default=30)
    ap.add_argument("--path-hz", type=float, default=1)
    ap.add_argument("--map-hz", type=float, default=0.5)
    ap.add_argument("--map-every", type=float, default=2)
    ap.add_argument("--late-after", type=float, default=5)
    ap.add_argument("--min-psnr", type=float, default=33)
    ap.add_argument("--out")
    a = ap.parse_args()
    bag = load_bag(a.bag)
    rep = Report("foxglove")
    st = State()
    out = {}

    async def full_then_done():
        await client_full(a, rep, st, out)
        st.done.set()

    await asyncio.wait_for(asyncio.gather(full_then_done(), client_partial(a, rep, st, out), client_late(a, rep, st, out, bag),
                                          client_slow(a, rep, st, out)), timeout=900)
    check_full(a, rep, out, bag)
    print(f"[foxglove] slow client read {out.get('slow_received')} messages after the run", flush=True)
    if a.out:
        rep.save(a.out, {"counts": {t: len(v) for t, v in out["full"]["got"].items()}, "slow_received": out.get("slow_received")})
    print(f"[foxglove] {'ALL PASSED' if rep.ok else 'SOME FAILED'}", flush=True)
    return 0 if rep.ok else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
