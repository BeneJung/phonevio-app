#!/usr/bin/env python3
"""One table from the timing.json files the app writes beside each result (phone_vio/timing.json,
variant_timing.json, orbslam3_timing.json; Experiments runs keep theirs as runs/<id>/timing.json).

usage: timing_table.py <file or folder> ...   (folders are searched for *timing.json)
       --stages   one row per stage as well, with ms per frame

Plain Python 3, no packages needed.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path


def _files(args: list[str]) -> list[Path]:
    out: list[Path] = []
    for a in args:
        p = Path(a)
        if p.is_dir():
            out += sorted(q for q in p.rglob("*timing.json") if q.is_file())
        elif p.is_file():
            out.append(p)
    return out


def _name(path: Path) -> str:
    # the recording's folder and, when it is not the usual place, the way to the file
    parts = path.parts
    if "phone_vio" in parts:
        i = parts.index("phone_vio")
        rest = "/".join(parts[i + 1:])
        return f"{parts[i - 1] if i else '?'}/{rest}"
    return "/".join(parts[-2:])


def main(argv: list[str]) -> int:
    stages = "--stages" in argv
    files = _files([a for a in argv if a != "--stages"])
    if not files:
        print(__doc__)
        return 1
    rows = []
    for f in files:
        try:
            d = json.loads(f.read_text())
        except (OSError, ValueError) as e:
            print(f"skipped {f}: {e}", file=sys.stderr)
            continue
        rows.append((f, d))
    head = f"{'file':44} {'engine':9} {'total s':>8} {'frames':>6} {'ms/frame':>8} {'runs':>4} " \
           f"{'thermal':17} {'low power':9} device"
    print(head)
    print("-" * len(head))
    for f, d in rows:
        frames = d.get("frames") or 0
        total = d.get("total_s") or 0.0
        per = f"{1000 * total / frames:8.1f}" if frames else f"{'':>8}"
        thermal = f"{d.get('thermal_start', '?')}>{d.get('thermal_end', '?')}"
        print(f"{_name(f)[-44:]:44} {d.get('engine', '?'):9} {total:8.2f} {frames:6d} {per} "
              f"{d.get('runs', 1):4d} {thermal:17} {'yes' if d.get('low_power_mode') else 'no':9} "
              f"{d.get('device', '?')} ({d.get('cores', '?')} cores)")
        during = d.get("during_recording")
        if during:
            # Computed during the recording (timing.json, "during_recording").
            b = during.get("backlog_at_stop", {})
            th = during.get("thermal", {})
            used = "used" if during.get("used") else f"not used: {during.get('not_used_because', '?')}"
            print(f"    during the recording ({during.get('input', '?')}, {used}): "
                  f"left at the stop {b.get('video_s', 0):.1f} s of video ({b.get('frames', 0)} frames), "
                  f"stop to the rest done {during.get('stop_to_backlog_done_s', 0):.1f} s, "
                  f"stop to result {during.get('stop_to_result_s', 0):.1f} s; "
                  f"recorder left out {during.get('recorder_dropped_frames', 0)} frames, "
                  f"its writer waited {during.get('writer_waited_s', 0):.2f} s, "
                  f"paused {during.get('pauses', {}).get('count', 0)} times; "
                  f"thermal {th.get('at_start', '?')}>{th.get('highest', '?')}>{th.get('at_stop', '?')}"
                  + (f", join {during['join'].get('s', 0):.2f} s" if "join" in during else ""))
            if "delay_from" in during or "delay_final_s" in during:
                # ORB-SLAM3 (orbslam3_timing.json): what it started with, and its end after the stop.
                ms = lambda k: f"{1000 * during[k]:.2f} ms" if k in during else "-"
                print(f"      ORB-SLAM3 started at {during.get('started_at_s', float('nan')):.1f} s of the recording, "
                      f"delay {ms('delay_used_s')} ({during.get('delay_from', '-')}), final {ms('delay_final_s')}, "
                      f"redone after the stop: {'yes' if during.get('redone') else 'no'}; "
                      f"stop to its end done {during.get('stop_to_end_done_s', 0):.1f} s")
        if stages:
            if d.get("tracker"):
                print(f"    tracker ran on: {d['tracker']}")
            for s in d.get("stages", []):
                n = s.get("frames")
                ms = f"{1000 * s['seconds'] / n:7.2f} ms per frame ({n})" if n else ""
                print(f"    {s['name'][:40]:40} {s['seconds']:8.2f} s  {ms}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
