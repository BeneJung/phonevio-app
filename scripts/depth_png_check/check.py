"""PhoneVIO: compares depth PNGs from the old encoder (lodepng) and the new one (ImageIO).

Called by run.sh: check.py <work folder> [depth folder ...]. Makes the test depth maps,
encodes each with both, decodes every file with ImageIO (the app's way), PIL and OpenCV,
and compares pixel values, bit depth, colour type, width and height. Then times both on a
256x192 frame. Writes <work folder>/report.json and prints a summary.
"""

from __future__ import annotations

import json
import struct
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

WORK = Path(sys.argv[1])
DEPTH_DIRS = [Path(p) for p in sys.argv[2:]]
LODE, SWIFT = WORK / "lodepng_harness", WORK / "depth_png_swift"
rng = np.random.default_rng(21)


def millimetres(m: np.ndarray) -> np.ndarray:
    """What both encoders should store: Float32 metres * 1000, rounded half away from zero."""
    mm = (m.astype(np.float32) * np.float32(1000)).astype(np.float64)
    mm = np.sign(mm) * np.floor(np.abs(mm) + 0.5)
    return np.clip(np.nan_to_num(mm, nan=0.0), 0, 65535).astype(np.uint16)


def from_mm(mm: np.ndarray) -> np.ndarray:
    return (mm.astype(np.float32) / np.float32(1000)).astype(np.float32)


def ihdr(path: Path) -> dict:
    b = path.read_bytes()
    assert b[:8] == b"\x89PNG\r\n\x1a\n"
    w, h, depth, ctype, comp, filt, inter = struct.unpack(">IIBBBBB", b[16:29])
    chunks, i = [], 8
    while i < len(b):
        n = struct.unpack(">I", b[i:i + 4])[0]
        chunks.append(b[i + 4:i + 8].decode())
        i += 12 + n
    return {"width": w, "height": h, "bit_depth": depth, "colour_type": ctype, "interlace": inter,
            "chunks": chunks, "bytes": len(b)}


def chunk_names(chunks: list[str]) -> str:
    out = []
    for c in chunks:
        if not out or out[-1] != c:
            out.append(c)
    return ",".join(out)


def as16(a: np.ndarray, bit_depth: int) -> np.ndarray:
    """Decoded values as 16-bit levels, so files of different bit depth can be compared."""
    if a.dtype == bool:
        return a.astype(np.uint16) * 65535
    if bit_depth == 16 and a.dtype != np.uint8:
        return a.astype(np.uint16)
    return a.astype(np.uint16) * 257          # 8-bit (or smaller, expanded by the decoder)


# ---- test depth maps (metres, Float32) ----
cases: dict[str, np.ndarray] = {}
W, H = 256, 192
cases["random_lidar_256x192"] = rng.uniform(0, 10, (H, W)).astype(np.float32)
cases["random_full_range_256x192"] = rng.uniform(0, 65.535, (H, W)).astype(np.float32)
cases["random_mm_all_values_256x256"] = from_mm(rng.permutation(65536).reshape(256, 256))
cases["ramp_rows_256x192"] = from_mm(np.arange(W * H).reshape(H, W))
cases["ramp_cols_256x192"] = from_mm(np.tile(np.linspace(0, 65535, W).round(), (H, 1)))
cases["zeros_256x192"] = np.zeros((H, W), np.float32)
cases["max_65535_256x192"] = from_mm(np.full((H, W), 65535))
cases["zero_and_max_checker_256x192"] = from_mm(((np.indices((H, W)).sum(0) % 2) * 65535))
cases["multiples_of_257_256x192"] = from_mm(rng.integers(0, 256, (H, W)) * 257)
cases["ten_values_256x192"] = from_mm(rng.choice([300, 301, 1234, 2000, 2500, 4999, 5000, 777, 65000, 1], (H, W)))
cases["ten_multiples_of_257_256x192"] = from_mm(rng.choice(np.arange(10) * 257 * 7, (H, W)))
y, x = np.mgrid[0:H, 0:W]
cases["smooth_room_256x192"] = (1.5 + 2.5 * x / W + 0.4 * np.sin(y / 9) + rng.normal(0, 0.004, (H, W))).astype(np.float32)
for w, h in [(1, 1), (3, 5), (7, 1), (1, 7), (255, 191), (257, 193), (641, 479), (1920, 1440)]:
    cases[f"odd_random_{w}x{h}"] = rng.uniform(0, 8, (h, w)).astype(np.float32)
# exact ties: Float32 values whose product with 1000 is k + 0.5
cand = (rng.uniform(0, 60, 2_000_000).astype(np.float32) * np.float32(1000))
cand = (np.floor(cand) + np.float32(0.5)).astype(np.float32) / np.float32(1000)
ties = cand[(cand * np.float32(1000)) % 1 == 0.5][:W * H]
cases["ties_k_plus_half"] = np.resize(ties, (H, W)).astype(np.float32)
# outside the range (the old cast is undefined there; the new code clamps)
edge = np.array([np.nan, np.inf, -np.inf, -1.0, -0.0004, -0.0006, 65.5354, 65.5356, 65.536, 70.0, 1e10, 0.0], np.float32)
cases["out_of_range_12x1"] = edge.reshape(1, -1)
real: dict[str, np.ndarray] = {}
for d in DEPTH_DIRS:
    for p in sorted(d.glob("*.png")):
        key = f"real:{d.parent.name}/{p.name}"
        real[key] = cv2.imread(str(p), cv2.IMREAD_UNCHANGED)
        cases[key] = from_mm(real[key])

names = list(cases)
(WORK / "in").mkdir(exist_ok=True)
for enc in ("lodepng", "imageio"):
    (WORK / enc).mkdir(exist_ok=True)
lists = {"lodepng": [], "imageio": []}
for i, n in enumerate(names):
    a = np.ascontiguousarray(cases[n], np.float32)
    a.tofile(WORK / "in" / f"{i:05d}.f32")
    for enc in lists:
        lists[enc].append(f"{WORK / 'in' / f'{i:05d}.f32'} {a.shape[1]} {a.shape[0]} {WORK / enc / f'{i:05d}.png'}")
for enc in lists:
    (WORK / f"{enc}.list").write_text("\n".join(lists[enc]) + "\n")
print(subprocess.run([str(LODE), "list", str(WORK / "lodepng.list")], check=True, capture_output=True, text=True).stdout.strip())
print(subprocess.run([str(SWIFT), "list", str(WORK / "imageio.list")], check=True, capture_output=True, text=True).stdout.strip())

# ImageIO decoding of every file, through the Swift tool
(WORK / "dec").mkdir(exist_ok=True)
dec_lines = []
for i in range(len(names)):
    for enc in lists:
        dec_lines.append(f"{WORK / enc / f'{i:05d}.png'} {WORK / 'dec' / f'{enc}_{i:05d}.u16'}")
(WORK / "decode.list").write_text("\n".join(dec_lines) + "\n")
imageio_info = {}
for line in subprocess.run([str(SWIFT), "decode", str(WORK / "decode.list")], check=True,
                           capture_output=True, text=True).stdout.splitlines():
    f = line.split(" ")
    imageio_info[f[0]] = {"bits": int(f[-4]), "width": int(f[-3]), "height": int(f[-2]), "components": int(f[-1])}

report = {"cases": {}, "summary": {}}
problems: list[str] = []      # new encoder
old_misread: list[str] = []   # old encoder (its own choice of a smaller PNG type)
pix_differ_lode_vs_new: list[str] = []
sizes = {"lodepng": 0, "imageio": 0}
real_sizes = {"lodepng": 0, "imageio": 0, "frames": 0}
for i, n in enumerate(names):
    a = cases[n]
    want = millimetres(a)
    entry = {"shape": list(a.shape)}
    decoded = {}
    for enc in lists:
        path = WORK / enc / f"{i:05d}.png"
        hdr = ihdr(path)
        info = imageio_info[str(path)]
        raw_io = np.fromfile(WORK / "dec" / f"{enc}_{i:05d}.u16", np.uint16).reshape(info["height"], info["width"])
        if info["bits"] == 8:
            raw_io = raw_io.astype(np.uint8)
        pil = np.array(Image.open(path))
        ocv = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        vals = {"imageio": as16(raw_io, hdr["bit_depth"]), "pil": as16(pil, hdr["bit_depth"]),
                "cv2": as16(ocv, hdr["bit_depth"])}
        entry[enc] = {**{k: hdr[k] for k in ("bit_depth", "colour_type", "width", "height", "interlace", "bytes")},
                      "chunks": hdr["chunks"], "imageio_bits": info["bits"],
                      "pil_dtype": str(pil.dtype), "cv2_dtype": str(ocv.dtype)}
        for dec, v in vals.items():
            ok = v.shape == want.shape and np.array_equal(v, want)
            entry[enc][f"{dec}_equals_expected"] = bool(ok)
            if not ok and not n.startswith("out_of_range"):
                (problems if enc == "imageio" else old_misread).append(f"{n}: {enc} file read by {dec} differs from the expected millimetres")
        decoded[enc] = vals
        # 16-bit grey as stored: what a reader expecting the documented format gets
        entry[enc]["raw16_equals_expected"] = bool(hdr["bit_depth"] == 16 and pil.dtype == np.uint16
                                                   and np.array_equal(pil, want))
        sizes[enc] += hdr["bytes"]
        if n.startswith("real:"):
            real_sizes[enc] += hdr["bytes"]
    if n.startswith("real:"):
        real_sizes["frames"] += 1
        entry["new_equals_phone_file"] = bool(np.array_equal(decoded["imageio"]["pil"], real[n]))
        entry["lodepng_mac_bytes_equal_phone_file"] = (WORK / "lodepng" / f"{i:05d}.png").read_bytes() == \
            (next(d for d in DEPTH_DIRS if d.parent.name == n[5:].split("/")[0]) / n.split("/")[-1]).read_bytes()
        if not entry["new_equals_phone_file"]:
            problems.append(f"{n}: new file differs from the file the phone wrote")
    same = all(np.array_equal(decoded["lodepng"][d], decoded["imageio"][d]) for d in decoded["lodepng"])
    entry["same_pixels_old_new"] = bool(same)
    entry["same_header_old_new"] = all(entry["lodepng"][k] == entry["imageio"][k]
                                       for k in ("bit_depth", "colour_type", "width", "height"))
    if not same:
        pix_differ_lode_vs_new.append(n)
    if n.startswith("out_of_range"):
        entry["values"] = {"metres": [float(v) for v in a.ravel()],
                           "lodepng": decoded["lodepng"]["pil"].ravel().tolist(),
                           "imageio": decoded["imageio"]["pil"].ravel().tolist()}
    report["cases"][n] = entry

synthetic = [n for n in names if not n.startswith("real:")]
nreal = len(names) - len(synthetic)
hdr_diff = [n for n in names if not report["cases"][n]["same_header_old_new"]]
summary = {
    "cases": len(names), "synthetic": len(synthetic), "real_frames": nreal,
    "pixels_differ_old_vs_new": pix_differ_lode_vs_new,
    "header_differs_old_vs_new": {n: [report["cases"][n]["lodepng"]["bit_depth"], report["cases"][n]["lodepng"]["colour_type"]]
                                  for n in hdr_diff},
    "new_always_16bit_grey": all(report["cases"][n]["imageio"]["bit_depth"] == 16 and report["cases"][n]["imageio"]["colour_type"] == 0
                                 for n in names),
    "new_chunks": sorted({chunk_names(report["cases"][n]["imageio"]["chunks"]) for n in names}),
    "old_chunks": sorted({chunk_names(report["cases"][n]["lodepng"]["chunks"]) for n in names}),
    "problems_new_encoder": problems,
    "old_encoder_files_misread": old_misread,
    "bytes_all": sizes, "bytes_real": real_sizes,
}
if nreal:
    summary["real_new_equals_phone_file"] = sum(report["cases"][n]["new_equals_phone_file"] for n in names if n.startswith("real:"))
    summary["real_lodepng_mac_bytes_equal_phone_file"] = sum(report["cases"][n]["lodepng_mac_bytes_equal_phone_file"]
                                                             for n in names if n.startswith("real:"))
    summary["out_of_range"] = report["cases"]["out_of_range_12x1"]["values"]
report["summary"] = summary

# ---- timing on 256x192 ----
timing = {}
for label, n in [("real", next((k for k in names if k.startswith("real:")), None)), ("smooth_room", "smooth_room_256x192"),
                 ("random_lidar", "random_lidar_256x192")]:
    if n is None:
        continue
    f = WORK / "in" / f"{names.index(n):05d}.f32"
    timing[label] = {}
    for enc, exe in (("lodepng", LODE), ("imageio", SWIFT)):
        out = subprocess.run([str(exe), "time", str(f), "256", "192", "300"], check=True, capture_output=True, text=True).stdout
        timing[label][enc] = out.strip()
report["summary"]["timing_256x192"] = timing
(WORK / "report.json").write_text(json.dumps(report, indent=1))
print(json.dumps(report["summary"], indent=1))
