#!/usr/bin/env python3
"""Offline test of the --live experimental path (no printer, no camera).

1. LiveRecorder.samples(): synthetic band crops + motion history -> widths.
2. compare_live(): synthetic live trace = sweep trace shifted by d=8 mm
   plus noise; must recover the shift, high correlation, and the same
   winning PA as the sweep.
"""
import sys
import types

import numpy as np

sys.path.insert(0, ".")
import cv2
import configparser

from pa_nc import analyzer
import pa_nc_calibrate as P

PPM = 62.4
HW = 120
BANDH = 60
W0 = 0.48

# ---------- 1. samples(): crop -> width via measure_width ----------
cfg = configparser.ConfigParser()
cfg.read_dict({
    "camera": {"snapshot_url": "http://x/?action=snapshot",
               "px_per_mm": str(PPM), "measure_row_top": "620",
               "measure_row_bottom": "680", "search_center_x": "989",
               "search_halfwidth": str(HW)},
    "scan": {"cam_latency_s": "0.041"},
})


class FakeMR:
    base = "http://x"


rec = P.LiveRecorder(cfg, FakeMR())
rng = np.random.default_rng(7)
raw, hist = [], []
for i in range(400):
    crop = np.full((BANDH, 2 * HW), 40, np.uint8)
    wpx = int(round(W0 * PPM))
    c = HW + rng.integers(-3, 4)
    crop[:, c - wpx // 2:c + wpx // 2] = 200
    crop = cv2.GaussianBlur(crop, (3, 3), 0)
    t = 100.0 + i * 0.033
    rec.raw.append((t, crop))
    hist.append((t, 20.0 + i * 0.65))   # nozzle sweeping Y20 -> ~Y280
rec.hist = sorted(hist)
smp = rec.samples()
ws = [w for _, w in smp]
print(f"samples: {len(smp)}/400, width mean={np.mean(ws):.3f} "
      f"std={np.std(ws):.4f} (expect ~{W0})")
assert len(smp) > 350, "too few samples survived gating"
assert abs(np.mean(ws) - W0) < 0.05, f"width bias: {np.mean(ws)}"
assert np.std(ws) < 0.05, f"width noise too high: {np.std(ws)}"

# ---------- 2. compare_live(): shift recovery + ranking ----------
LINES = [(20.0 + i * 2.0, 20.0 + i * 29.0, 20.0 + (i + 1) * 29.0,
          20.0 + i * 29.0 + 4.0, 20.0 + i * 29.0 + 20.0) for i in range(9)]
PAS = [0.010 * i for i in range(9)]
D_TRUE = 8.0

# synthetic sweep profile: bulges scale with |pa - 0.035|
ys = np.arange(20.0, 280.0, 0.4)
prof_all = []
for y in ys:
    i = min(max(int((y - 20) // 29), 0), 8)
    dev = abs(PAS[i] - 0.035)
    bulge = 0.25 * dev / 0.08 if (LINES[i][3] < y < LINES[i][3] + 1.5 or
                                  LINES[i][4] < y < LINES[i][4] + 1.5) else 0.0
    prof_all.append((float(y), W0 + bulge + rng.normal(0, 0.01)))

# live trace: same widths, nozzle_y = bead_y - D_TRUE, extra noise
live = [(float(y - D_TRUE), w + rng.normal(0, 0.015)) for y, w in prof_all]

fake_rec = types.SimpleNamespace(samples=lambda: live, raw=[1] * len(live))

# patch profile_from_frames: compare_live re-derives the sweep profile from
# frames; feed it the synthetic one instead.
orig_pff = analyzer.profile_from_frames
analyzer.profile_from_frames = lambda *a, **k: prof_all
res = P.compare_live(fake_rec, [], LINES, PAS, cfg,
                     [analyzer.score_line([(y, w) for y, w in prof_all
                                           if LINES[i][1] + 2 <= y <= LINES[i][2] - 2],
                                          (LINES[i][3], LINES[i][4]))
                                          for i in range(9)],
                     0.035, label="synth")
analyzer.profile_from_frames = orig_pff

print(f"\nresult: shift={res['shift_mm']:+.1f} (true {D_TRUE:+.1f}), "
      f"corr={res['corr']:.3f}, live best PA={res['best_pa']}")
assert abs(res["shift_mm"] - D_TRUE) <= 0.5, "shift recovery failed"
assert res["corr"] > 0.8, f"correlation too low: {res['corr']}"
assert res["best_pa"] is not None and abs(res["best_pa"] - 0.030) < 0.011, \
    f"wrong winner: {res['best_pa']}"
print("LIVE PATH TEST PASSED")
