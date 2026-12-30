#!/usr/bin/env python3
"""End-to-end synthetic test of the pa_nc CV pipeline.

Simulates nozzle-cam frames of Y-direction PA test lines: bead width varies
along the line with bulges at the speed transitions whose magnitude scales
with |PA_printed - PA_true|. The pipeline must recover PA_true from width
consistency alone.
"""

import sys

import numpy as np

sys.path.insert(0, ".")
from pa_nc import analyzer

H, W = 720, 1280
PPM = 67.0                    # px per mm at measurement band (3DO @ ~1080p)
BAND = (300, 360)             # fixed row band used for every frame
CENTER = 640                  # bead center column in image
HALF = 60                     # search halfwidth px
W0 = 0.48                     # nominal bead width mm (0.4 nozzle x1.2)
L = 40.0                      # line length mm
Y0 = 20.0                     # line start Y
T1 = Y0 + 0.15 * L            # accel transition
T2 = Y0 + 0.70 * L            # decel transition
PA_TRUE = 0.045
RNG = np.random.default_rng(42)


def gauss(x, mu, sig):
    return np.exp(-0.5 * ((x - mu) / sig) ** 2)


def true_width(y, pa_printed, t1, t2):
    """Width profile: deviations vanish exactly at PA_TRUE."""
    e = PA_TRUE - pa_printed
    bulge = 6.0 * (gauss(y, t2, 2.0) + gauss(y, t2 + 1.5, 2.5))
    neck = -6.0 * gauss(y, t1 + 1.0, 1.5)
    return W0 * (1.0 + e * (bulge + neck))


def make_frame(y_scan, pa_printed, t1, t2):
    """One camera frame at scan position y_scan."""
    frame = np.full((H, W), 55.0)
    # plate: vertical illumination gradient + speckle (textured PEI)
    frame += np.linspace(-12, 12, H)[:, None]
    frame += RNG.normal(0, 6.0, (H, W))
    r0, r1 = BAND
    for r in range(r0 - 10, r1 + 10):
        y = y_scan + (r1 - r) / PPM
        w_px = true_width(y, pa_printed, t1, t2) * PPM
        jitter = RNG.normal(0, 0.5)
        left = CENTER - w_px / 2 + jitter
        right = CENTER + w_px / 2 + jitter
        c0 = max(0, int(left))
        c1 = min(W, int(right) + 1)
        # soft edges: partial coverage at boundaries
        frame[r, c0:c1] += 130.0
        if c0 > 0:
            frame[r, c0 - 1] += 65.0
        if c1 < W:
            frame[r, c1] += 65.0
    return np.clip(frame, 0, 255).astype(np.uint8)


def run():
    """Stacked left-edge layout: 9 lines end-to-end Y20->280 at one X, one
    continuous scan, per-line segmentation by Y range (mirrors calibrate)."""
    pas = [round(0.01 * i, 4) for i in range(9)]   # 0.00 .. 0.08
    y_start, y_end = 20.0, 280.0
    L = (y_end - y_start) / len(pas)
    # one frame stream for the whole column; each Y belongs to one line/PA
    frames = []
    y = y_start - 3.0
    while y <= y_end + 3.0:
        idx = min(max(int((y - y_start) / L), 0), len(pas) - 1)
        ly0 = y_start + idx * L
        t1, t2 = ly0 + 0.15 * L, ly0 + 0.70 * L
        frames.append((y, make_frame(y, pas[idx], t1, t2)))
        y += 4.0
    prof_all = analyzer.profile_from_frames(frames, BAND, CENTER, HALF, PPM)
    scores = []
    for i, pa in enumerate(pas):
        ly0 = y_start + i * L
        ly1 = ly0 + L
        t1, t2 = ly0 + 0.15 * L, ly0 + 0.70 * L
        prof = [(yy, w) for yy, w in prof_all if ly0 <= yy <= ly1]
        s = analyzer.score_line(prof, (t1, t2))
        scores.append(s)
        print(f"PA={pa:.2f} samples={len(prof):4d} score={s:.5f}")

    best_pa, i = analyzer.pick_best_pa(scores, pas)
    print(f"\ntrue PA = {PA_TRUE}, recovered = {best_pa:.4f} (best line {i + 1})")
    assert abs(best_pa - PA_TRUE) < 0.010, "recovered PA too far from truth"

    # single-frame measure_width sanity
    f = make_frame(y_start + L / 2, PA_TRUE, y_start + 0.15 * L, y_start + 0.70 * L)
    m = analyzer.measure_width(f, BAND, CENTER, HALF, PPM)
    print(f"single-frame width: {m['width_mm']:.3f} mm (expect ~{W0}), "
          f"contrast {m['contrast']:.0f}, ok={m['ok']}")
    assert m["ok"] and abs(m["width_mm"] - W0) < 0.05
    print("\nPASS: pipeline recovers PA from bead-width consistency")


if __name__ == "__main__":
    run()
