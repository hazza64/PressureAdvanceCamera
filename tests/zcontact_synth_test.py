#!/usr/bin/env python3
"""Synthetic end-to-end test for the optical Z-contact detector.

Models the real physics: ground FOV shrinks proportional to nozzle-bed
distance (zoom about the optical axis), pipeline latency between frame
content and receive time, JPEG stream artifacts, sensor noise, toolhead
ringing on the Tap rail just after contact, and independently-timestamped
endstop/motion pollers on the real clock. Verifies the recovered contact Z
against ground truth through the full LED-edge latency-cancelling chain.

Run: env -u PYTHONPATH python tests/zcontact_synth_test.py
"""

import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from pa_nc import zcontact  # noqa: E402

rng = np.random.default_rng(42)

# --- scenario parameters (ground truth) ---
FPS = 30.0
V = 1.0                 # descent mm/s
Z_START = 6.0           # carriage Z at descent start (bed contact Z = 0)
D0 = 6.0                # bed distance at start, mm
T_LED = 1.0             # LED edge, content time
DWELL = 2.0             # LED -> descent start, print time
T0 = T_LED + DWELL      # descent start, content time
T_CONTACT = T0 + 5.7    # contact at content time; true contact Z:
Z_TRUE = Z_START - V * (T_CONTACT - T0)   # = 0.3
L = 0.08                # camera pipeline latency
POLL_J = 0.006          # poller timestamp jitter
T_END = T_CONTACT + 1.4
Z_REF = Z_START - V * (T_CONTACT + 0.45 - T0)  # opto fires 0.45 mm past contact


def make_texture(h=1080, w=1920):
    t = rng.random((h // 8, w // 8)) * 255.0
    t = cv2.resize(t, (w, h), interpolation=cv2.INTER_CUBIC)
    t = cv2.GaussianBlur(t, (0, 0), 3.0)
    return (60 + 140 * (t - t.min()) / (t.max() - t.min())).astype(np.float32)


def render(tex, content_t, zoom_center=(960, 750)):
    """One frame: zoom by D0/d(content), dark before LED, JPEG + noise."""
    t = max(0.0, content_t - T0)
    d = max(D0 - V * t, 0.05)
    if content_t < T_CONTACT:
        s = D0 / d
    else:
        s = D0 / max(D0 - V * (T_CONTACT - T0), 0.05)  # frozen after contact
    cx, cy = zoom_center
    M = cv2.getRotationMatrix2D((cx, cy), 0, s)
    img = cv2.warpAffine(tex, M, (tex.shape[1], tex.shape[0]),
                         flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    # toolhead ringing on the rail for ~0.12 s after contact
    if T_CONTACT < content_t < T_CONTACT + 0.12:
        sh = rng.normal(0, 1.5, 2)
        img = cv2.warpAffine(img, np.float32([[1, 0, sh[0]], [0, 1, sh[1]]]),
                             (img.shape[1], img.shape[0]),
                             borderMode=cv2.BORDER_REFLECT)
    if content_t < T_LED:
        img = img * 0.25
    img = img + rng.normal(0, 1.0, img.shape)
    ok, enc = cv2.imencode(".jpg", np.clip(img, 0, 255).astype(np.uint8),
                           [cv2.IMWRITE_JPEG_QUALITY, 85])
    return cv2.imdecode(enc, cv2.IMREAD_GRAYSCALE)


def main():
    tex = make_texture()
    n = int(T_END * FPS)
    frames, times = [], []
    for i in range(n):
        content = i / FPS
        frames.append(render(tex, content))
        times.append(content + L + rng.normal(0, 0.002))  # receive + jitter

    # pollers on the real clock (no pipeline), 5 ms cadence + jitter
    hist, estops = [], []
    tp = 0.0
    while tp < T_END:
        z = Z_START - V * max(0.0, tp - T0)
        hist.append((tp + rng.normal(0, POLL_J), max(z, Z_START - V * (T_CONTACT + 0.75 - T0))))
        estops.append((tp + rng.normal(0, POLL_J),
                       "TRIGGERED" if tp >= T_CONTACT + 0.45 else "open"))
        tp += 0.005

    meta = dict(z_start=Z_START, v_mm_s=V, dwell_s=DWELL, z_ref=Z_REF)
    rep = zcontact.analyze_capture(meta, frames, times, estops, hist)

    print(f"true contact Z = {Z_TRUE:.3f}")
    assert rep.get("ok"), f"detect failed: {rep.get('reason')}"
    cz, det = rep["contact"], rep["det"]
    print(f"recovered contact Z = {cz['z']:.3f} +/- {cz['half']:.3f} "
          f"(bracket {cz['z_lo']:.3f}..{cz['z_hi']:.3f}, "
          f"noise {det['noise']:.2f}, thr {det['threshold']:.2f}, "
          f"ringing {det['ringing']:.2f})")
    err = abs(cz["z"] - Z_TRUE)
    assert err <= 2.0 * V / FPS, f"contact Z error {err:.3f} too large"
    assert cz["half"] <= 1.2 * V / FPS, f"bracket too wide: {cz['half']:.3f}"
    assert cz["z_lo"] - V / FPS <= Z_TRUE <= cz["z_hi"] + V / FPS, \
        "truth outside bracket"

    o = rep["opto"]
    print(f"opto cross-check: model {o['z_model']:.3f} vs ref {o['z_ref']:.3f} "
          f"(drift {o['drift']:+.3f}), lift+squish "
          f"{o['lift_plus_squish']:.3f} (true 0.45)")
    assert o["ok"], "opto cross-check failed"
    assert abs(o["lift_plus_squish"] - 0.45) < 0.08

    mc = rep["motion_check"]
    print(f"motion cross-check: latency {mc['pipeline_latency_s'] * 1000:.0f} ms "
          f"(true {L * 1000:.0f}), Z hist {mc['z_hist']:.3f} vs model "
          f"{mc['z_model']:.3f} (delta {mc['delta']:+.3f})")
    assert abs(mc["pipeline_latency_s"] - L) < 0.04  # within ~1 frame
    assert abs(mc["delta"]) < 0.05

    # negative control: a still capture must NOT report a freeze
    still = [render(tex, T_CONTACT + 1.0) for _ in range(60)]
    d = zcontact.diff_series(still, *zcontact.roi_slices(still[0].shape))
    det2 = zcontact.detect_freeze(d)
    assert not det2["ok"], "false freeze on still scene"
    print(f"still-scene control: no freeze (threshold {det2.get('threshold', 0):.2f}) — OK")
    print("ALL SYNTHETIC ZCONTACT CHECKS PASSED")


if __name__ == "__main__":
    main()
