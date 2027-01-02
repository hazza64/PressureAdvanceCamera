#!/usr/bin/env python3
"""pa_nc calibrate — nozzle-cam pressure advance calibration.

Prints a Y-direction slow-fast-slow line pattern (one line per PA value),
scans each line with the nozzle camera, measures bead width at a fixed row
band of the image, and sets the PA whose width profile is steadiest.

Supports coarse-to-fine two-stage calibration and automatic +5 mm X-index
retries if a pass produces a poor read.

Usage:
  pa_nc_calibrate.py --conf pa_nc.conf [--skip-pattern] [--scan-only]
                     [--pattern-only] [--no-apply] [--no-fine] [--out DIR]
"""

import argparse
import bisect
import configparser
import json
import math
import os
import threading
import time

import cv2
import numpy as np

from pa_nc import analyzer
from pa_nc.pattern import generate_pattern, pa_values


def load_conf(path):
    c = configparser.ConfigParser()
    c.read(path)
    return c


def analyzer_capture(snap):
    from pa_nc.moonraker_client import capture
    return capture(snap)


def _save_annotated(frame, scan_dir, y, top, bot, cx, hw):
    """Save BGR frame with ROI box drawn 2 px OUTSIDE the band."""
    ann = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    cv2.rectangle(ann, (cx - hw - 2, top - 2), (cx + hw + 2, bot + 2),
                  (0, 0, 255), 2)
    cv2.imwrite(os.path.join(scan_dir, f"f_{y:.2f}.jpg"), ann)


def run_scan_step(mr, cfg, lines, scan_dir):
    """Stepped stop-and-snap Y pass (fallback mode)."""
    snap = cfg.get("camera", "snapshot_url")
    dx = cfg.getfloat("camera", "offset_x")
    dy = cfg.getfloat("camera", "offset_y")
    z = cfg.getfloat("camera", "inspect_z")
    step = cfg.getfloat("scan", "step_mm", fallback=2.0)
    settle = cfg.getfloat("scan", "settle_s", fallback=0.35)
    margin = cfg.getfloat("scan", "margin_mm", fallback=3.0)
    top = cfg.getint("camera", "measure_row_top", fallback=0)
    bot = cfg.getint("camera", "measure_row_bottom", fallback=0)
    cx = cfg.getint("camera", "search_center_x", fallback=0)
    hw = cfg.getint("camera", "search_halfwidth", fallback=0)
    x = lines[0][0]
    y_lo = lines[0][1]
    y_hi = lines[-1][2]

    mr.gcode("G90\nM220 S100")
    mr.ensure_homed()
    mr.gcode(f"G1 Z{z} F1200\nM400")
    os.makedirs(scan_dir, exist_ok=True)
    frames = []
    y = y_lo - margin
    while y <= y_hi + margin:
        mr.move(x=x - dx, y=y - dy, speed=150)
        time.sleep(settle)
        frame = analyzer_capture(snap)
        _save_annotated(frame, scan_dir, y, top, bot, cx, hw)
        frames.append((y, frame))
        y += step
    return frames


def run_scan_continuous(mr, cfg, lines, scan_dir):
    """Single smooth linear Y sweep while grabbing MJPEG stream frames.

    Frame->Y mapping comes from polling Klipper's motion_report live_position
    during the sweep (real trapezoid profile, accel ramps included), not from
    an assumed constant velocity. cam_latency_s is only a first guess; a final
    auto-align against the known bead span removes the residual offset.
    """
    snap = cfg.get("camera", "snapshot_url")
    stream_url = snap.replace("?action=snapshot", "?action=stream")
    dx = cfg.getfloat("camera", "offset_x")
    dy = cfg.getfloat("camera", "offset_y")
    z = cfg.getfloat("camera", "inspect_z")
    speed = cfg.getfloat("scan", "speed_mm_s", fallback=15.0)
    latency = cfg.getfloat("scan", "cam_latency_s", fallback=0.10)
    save_every = cfg.getfloat("scan", "save_every_mm", fallback=2.0)
    margin = cfg.getfloat("scan", "margin_mm", fallback=3.0)
    top = cfg.getint("camera", "measure_row_top", fallback=0)
    bot = cfg.getint("camera", "measure_row_bottom", fallback=0)
    cx = cfg.getint("camera", "search_center_x", fallback=0)
    hw = cfg.getint("camera", "search_halfwidth", fallback=0)
    x = lines[0][0]
    y_lo = lines[0][1]
    y_hi = lines[-1][2]
    y_start = y_lo - margin
    y_end = y_hi + margin

    cap = cv2.VideoCapture(stream_url)
    if not cap.isOpened():
        print("[pa_nc] stream open failed; falling back to stepped scan")
        return run_scan_step(mr, cfg, lines, scan_dir)

    mr.gcode("G90\nM220 S100")
    mr.ensure_homed()
    # Go dark for the approach move; the LED rising edge queued with the sweep
    # start is the timing trigger (measured below), so the conf cam_latency_s
    # is only a fallback.
    mr.gcode(f"SET_NOZZLE_LEDS_OFF\nG1 Z{z} F1200\nG1 X{x - dx:.2f} Y{y_start - dy:.2f} F9000\nM400")
    time.sleep(0.3)

    os.makedirs(scan_dir, exist_ok=True)
    raw = []            # (monotonic_t, gray_frame)
    hist = []           # (monotonic_t, live_y) from motion_report
    recording = threading.Event()
    stop_evt = threading.Event()

    def _reader():
        while not stop_evt.is_set():
            ok, bgr = cap.read()
            if not ok:
                continue
            if recording.is_set():
                t = time.monotonic()
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
                raw.append((t, gray))

    def _poller():
        # Own session: requests.Session is not thread-safe to share.
        # Stamp with local time.monotonic() midpoint so _reader and _poller
        # share the exact same clock with zero eventtime offset math.
        import requests as _rq
        s = _rq.Session()
        base = mr.base
        while not stop_evt.is_set():
            try:
                ta = time.monotonic()
                r = s.get(f"{base}/printer/objects/query",
                          params={"motion_report": ""}, timeout=2)
                tb = time.monotonic()
                r.raise_for_status()
                lp = r.json()["result"]["status"]["motion_report"]["live_position"]
                hist.append((0.5 * (ta + tb), lp[1]))
            except Exception:
                pass
            time.sleep(0.01)

    th = threading.Thread(target=_reader, daemon=True)
    ph = threading.Thread(target=_poller, daemon=True)
    th.start()
    ph.start()
    t0 = 0.0
    try:
        # Let reader drain any stale buffered frames before starting the move
        time.sleep(0.25)
        t0 = time.monotonic()
        recording.set()
        # LED ON is queued in the same block as the sweep: Klipper fires it at
        # the print time the previous move completed = sweep start. The frame
        # brightness jump therefore marks sweep start + true pipeline latency.
        mr.gcode(f"SET_NOZZLE_LEDS_ON\nG1 Y{y_end - dy:.2f} F{speed * 60.0:.1f}\nM400")
        time.sleep(max(latency, 0.15))
        recording.clear()
    finally:
        stop_evt.set()
        th.join(timeout=2.0)
        ph.join(timeout=2.0)
        cap.release()

    hist.sort()

    # LED-edge latency: the sweep block fired SET_NOZZLE_LEDS_ON at sweep start.
    # Find the brightness jump in the recorded frames; its frame time minus the
    # motion-start time from the poller history IS the true pipeline latency
    # (same monotonic clock, no eventtime math, measured per sweep).
    if len(raw) >= 10 and len(hist) >= 20:
        bt = np.array([t for t, _ in raw])
        bv = np.array([float(np.mean(g[top:bot, cx - hw:cx + hw]))
                       if g[top:bot, cx - hw:cx + hw].size else float(np.mean(g))
                       for _, g in raw])
        sm = np.convolve(bv, np.ones(3) / 3.0, mode="same")
        d = np.diff(sm)
        i = int(np.argmax(d))
        jump = float(d[i])
        y0 = y_start - dy
        t_start = next((ht for ht, hy in hist if hy > y0 + 0.05), None)
        meas = float(bt[i + 1] - t_start) if t_start is not None else None
        if meas is not None and jump > 10.0 and 0.02 <= meas <= 0.5:
            print(f"[pa_nc] LED-edge latency: {meas * 1000:.0f} ms "
                  f"(conf {latency * 1000:.0f} ms, jump {jump:.0f} gray)")
            latency = meas
        else:
            print(f"[pa_nc] LED edge unusable (jump={jump:.0f}, "
                  f"meas={meas}); keeping conf latency {latency * 1000:.0f} ms")

    if len(hist) < 20:
        print(f"[pa_nc] WARNING: only {len(hist)} motion samples; "
              f"falling back to linear time mapping")
        dur = (y_end - y_start) / speed
        frames = [(y_start + (t - t0 - latency) / max(dur, 1e-6) * (y_end - y_start), g)
                  for t, g in raw
                  if 0.0 <= (t - t0 - latency) <= dur]
    else:
        ht = [h[0] for h in hist]
        hy = [h[1] for h in hist]
        frames = []
        for t, gray in raw:
            tm = t - latency
            if tm < ht[0] or tm > ht[-1]:
                continue
            i = bisect.bisect_left(ht, tm)
            if i == 0:
                y = hy[0]
            elif i >= len(ht):
                y = hy[-1]
            else:
                f = (tm - ht[i - 1]) / max(ht[i] - ht[i - 1], 1e-9)
                y = hy[i - 1] + f * (hy[i] - hy[i - 1])
            if y_start - dy <= y <= y_end - dy:
                frames.append((y + dy, gray))

    # Final safety net: align measured bead span to the known pattern span.
    # Cancels any residual camera latency / clock-offset error.
    bead_ys = []
    for y, gray in frames:
        band = gray[top:bot, cx - hw:cx + hw]
        if band.size == 0:
            continue
        prof = np.median(band.astype(np.float64), axis=0)
        edge = float(np.median(np.concatenate([prof[:8], prof[-8:]])))
        if float(np.max(prof)) - edge > 20.0:
            bead_ys.append(y)
    if len(bead_ys) >= 10:
        shift = 0.5 * (bead_ys[0] + bead_ys[-1]) - 0.5 * (y_lo + y_hi)
        if abs(shift) <= 5.0:
            frames = [(y - shift, g) for y, g in frames]
            print(f"[pa_nc] continuous scan: {len(frames)} frames, "
                  f"{len(hist)} motion samples (auto-aligned Y by {-shift:+.2f} mm)")
        else:
            print(f"[pa_nc] continuous scan: {len(frames)} frames, {len(hist)} "
                  f"motion samples (align shift {shift:+.2f} mm out of range)")
    else:
        print(f"[pa_nc] continuous scan: {len(frames)} frames, {len(hist)} motion samples")

    last_saved = -1e9
    for y, gray in frames:
        if y - last_saved >= save_every:
            _save_annotated(gray, scan_dir, y, top, bot, cx, hw)
            last_saved = y
    return frames


def run_scan(mr, cfg, lines, scan_dir):
    """Dispatch continuous (smooth) or stepped scan based on [scan] mode."""
    mode = cfg.get("scan", "mode", fallback="continuous").strip().lower()
    if mode == "step":
        return run_scan_step(mr, cfg, lines, scan_dir)
    return run_scan_continuous(mr, cfg, lines, scan_dir)


def ooze_check(mr, cfg, out_dir):
    """Post-wipe ooze watchdog at scan height: frame-diff for fresh drool.

    Moves to inspect_z first (the tip sits exactly where calibration put
    it; at wipe-dock Z the frame is dark and the old brightness metric read
    zeros). The camera is rigid on the stationary toolhead, so the static
    scene — bed, tip, LEDs — cancels in a frame difference; only NEW
    material, a drool bead growing below the tip, survives as positive-diff
    pixels. Warn and record, never abort: the operator decides.
    """
    if not cfg.getboolean("scan", "ooze_check", fallback=True):
        return None
    snap = cfg.get("camera", "snapshot_url")
    n = cfg.getint("scan", "ooze_frames", fallback=6)
    interval = cfg.getfloat("scan", "ooze_interval", fallback=3.0)
    thresh = cfg.getint("scan", "ooze_px", fallback=150)
    top = cfg.getint("camera", "measure_row_top")
    cx = cfg.getint("camera", "search_center_x")
    half = cfg.getint("camera", "search_halfwidth")
    z = cfg.getfloat("camera", "inspect_z")
    roi = (slice(max(0, top - 60), max(1, top - 5)),
           slice(max(0, cx - half), cx + half))
    try:
        mr.gcode(f"G1 Z{z} F1200\nM400")
    except Exception:
        return None
    frames_dir = os.path.join(out_dir, "ooze")
    try:
        os.makedirs(frames_dir, exist_ok=True)
    except OSError:
        pass
    ref = None
    growths = []
    for i in range(n):
        try:
            frame = analyzer_capture(snap)
        except Exception as exc:
            print(f"[pa_nc] ooze check: capture failed ({exc}); skipping")
            return None
        if ref is None:
            ref = frame.astype(np.int16)
            growths.append(0)
        else:
            diff = frame.astype(np.int16) - ref
            growths.append(int(np.count_nonzero(diff[roi] > 40)))
        try:
            cv2.imwrite(os.path.join(frames_dir, f"ooze_{i:02d}.jpg"), frame)
        except OSError:
            pass
        if i < n - 1:
            time.sleep(interval)
    growth = max(growths[1:]) if len(growths) > 1 else 0
    flagged = growth > thresh
    msg = "FRESH OOZE" if flagged else "tip clean"
    print(f"[pa_nc] ooze check: {msg} (new-material px {growths}, "
          f"thresh {thresh})")
    return {"growths": growths, "growth": growth, "flagged": flagged}


def pre_scan(mr, cfg, scan_dir):
    """Pre-scan sequence per user spec: wipe, ooze check, wipe, inspect.

    The first wipe (right after the pattern-side park retract) gives the
    ooze check a clean baseline, so it measures what actually weeps from a
    clean tip during the check window. The second wipe clears that drool
    seconds before the sweep starts.
    """
    wipe = cfg.get("pattern", "wipe_macro", fallback="").strip()

    def _wipe(label):
        if not wipe:
            return
        print("[pa_nc] %s (sweep follows immediately)" % label
              if "pre-scan" in label else "[pa_nc] %s" % label)
        try:
            mr.gcode(wipe + chr(10) + "M400")
        except Exception as exc:
            print("[pa_nc] %s failed: %s" % (label, exc))

    _wipe("post-extrusion wipe (clean baseline for ooze check)")
    ooze = ooze_check(mr, cfg, scan_dir)
    _wipe("pre-scan wipe")
    return ooze


def score_frames(frames, lines, pas, cfg, label=""):
    """Score all lines from a scan pass. Trims 2 mm off line start/end seams."""
    band = (cfg.getint("camera", "measure_row_top"),
            cfg.getint("camera", "measure_row_bottom"))
    center = cfg.getint("camera", "search_center_x")
    half = cfg.getint("camera", "search_halfwidth")
    ppm = cfg.getfloat("camera", "px_per_mm")

    prof_all = analyzer.profile_from_frames(frames, band, center, half, ppm)
    scores = []
    for i, pa in enumerate(pas):
        _, ly0, ly1, t1, t2 = lines[i]
        # Trim start/end seam blobs (2 mm) while keeping both speed transitions
        prof_i = [(y, w) for y, w in prof_all if (ly0 + 2.0) <= y <= (ly1 - 2.0)]
        if len(prof_i) < 150:
            # Too few valid rows to trust: starve it out of best-line selection
            # instead of letting a 13-sample line win with a fluke score.
            scores.append(float("inf"))
            tag = f"[{label}] " if label else ""
            print(f"[pa_nc] {tag}line PA={pa:.4f} samples={len(prof_i)} "
                  f"score=inf (below 150-sample floor)")
            continue
        s = analyzer.score_line(prof_i, (t1, t2))
        scores.append(s)
        tag = f"[{label}] " if label else ""
        print(f"[pa_nc] {tag}line PA={pa:.4f} samples={len(prof_i)} score={s:.4f}")

    valid = [s for s in scores if math.isfinite(s)]
    if not valid:
        return scores, 0, None, -1, float("inf")
    best_pa, best_i = analyzer.pick_best_pa(scores, pas)
    best_score = float(scores[best_i])
    return scores, len(valid), best_pa, best_i, best_score


def is_good_read(valid_count, total_lines, best_score, max_good_score):
    min_valid = max(3, int(math.ceil(total_lines * 0.55)))
    return valid_count >= min_valid and math.isfinite(best_score) and best_score <= max_good_score


def submit_pattern(mr, pat):
    """Split pattern gcode into heat / home+mesh+purge / print lines by
    command markers (not positional indices) and submit each fire-and-forget
    so no single HTTP request outlives the 60 s nginx proxy_read_timeout.
    The lines block carries the completion watermark; wait_idle() polls it.
    Returns lines."""
    gcode, lines, _, _ = generate_pattern(pat)
    cmds = gcode.split("\n")
    # Lines block starts at the first SET_PRESSURE_ADVANCE (includes the tail
    # park/cool/wipe that follows the last line).
    lines_start = next((i for i, c in enumerate(cmds)
                        if c.startswith("SET_PRESSURE_ADVANCE")), len(cmds))
    # Back up over the per-line hop/drop/deretract preamble of line 1.
    while lines_start > 0 and cmds[lines_start - 1].startswith("G1"):
        lines_start -= 1
    # Heat block = everything through the last long temperature wait
    # (M190 bed soak, or M109 reheat); the rest of setup is quick moves.
    heat_end = lines_start
    for marker in ("M190", "M109"):
        idx = [i for i, c in enumerate(cmds[:lines_start]) if c.startswith(marker)]
        if idx:
            heat_end = idx[-1] + 1
            break
    heat = "\n".join(cmds[:heat_end])
    home = "\n".join(cmds[heat_end:lines_start])
    lines_g = "\n".join(cmds[lines_start:])
    slow = pat.get("slow_speed", 10)
    fast = pat.get("fast_speed", 100)
    dur = sum(((t2 - t1) / slow + (t1 - y0) / slow + (y1 - t2) / slow)
              for _, y0, y1, t1, t2 in lines)
    # Watermark must cover setup time too: lines start only after heat+home.
    setup = pat.get("setup", True)
    setup_s = 0.0
    if setup is True or setup == "full":
        setup_s = 420.0     # cold bed heat + homing + QGL + hotend soak
    elif setup == "reheat":
        setup_s = 150.0     # reheat from the 80%-temp inspection hold + wipe + prime
    if setup is True or setup in ("full", "reheat"):
        setup_s += 30.0     # tail park: big retract + hot wipe (no cool wait)
    if heat:
        mr.gcode(heat, wait_complete=False)
    if home:
        mr.gcode(home, wait_complete=False)
    flagged = mr.set_pa_flag(0)    # False if the flag macro isn't installed
    wm = mr.gcode(lines_g, wait_complete=False,
                  expect_s=setup_s + dur + 30.0)
    if not (flagged and mr.wait_pa_flag(timeout=setup_s + dur + 240.0)):
        mr.wait_idle(watermark=wm)
    return lines


def build_pat(cfg, args, x_pos, pas, setup_mode):
    return {
        "x_start": x_pos,
        "y_start": cfg.getfloat("pattern", "y_start"),
        "y_end": cfg.getfloat("pattern", "y_end", fallback=280.0),
        "line_length": cfg.getfloat("pattern", "line_length", fallback=0.0),
        "line_gap": cfg.getfloat("pattern", "line_gap", fallback=2.0),
        "pa_values": pas,
        "slow_speed": cfg.getfloat("pattern", "slow_speed", fallback=10),
        "fast_speed": cfg.getfloat("pattern", "fast_speed", fallback=100),
        "hotend_temp": args.hotend_temp or cfg.getfloat("pattern", "hotend_temp"),
        "bed_temp": args.bed_temp or cfg.getfloat("pattern", "bed_temp"),
        "bed_mesh": args.bed_mesh or cfg.get("pattern", "bed_mesh", fallback=""),
        "z_offset": args.z_offset if args.z_offset is not None
                    else cfg.getfloat("pattern", "z_offset", fallback=0.0),
        "wipe_macro": cfg.get("pattern", "wipe_macro", fallback=""),
        "nozzle_diameter": args.nozzle_diameter or cfg.getfloat(
            "pattern", "nozzle_diameter", fallback=0.4),
        "setup": setup_mode,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--conf", required=True)
    ap.add_argument("--skip-pattern", action="store_true")
    ap.add_argument("--pattern-only", action="store_true",
                    help="print pattern then stop (for camera calibration)")
    ap.add_argument("--no-apply", action="store_true")
    ap.add_argument("--no-fine", action="store_true",
                    help="skip the second tighter fine PA pass")
    ap.add_argument("--out", default="pa_nc_run")
    ap.add_argument("--hotend-temp", type=float, help="override conf hotend_temp")
    ap.add_argument("--bed-temp", type=float, help="override conf bed_temp")
    ap.add_argument("--nozzle-diameter", type=float,
                    help="override conf nozzle_diameter (mm)")
    ap.add_argument("--pa-start", type=float,
                    help="override conf pa_start (e.g. rescanning a fine column)")
    ap.add_argument("--pa-end", type=float, help="override conf pa_end")
    ap.add_argument("--pa-step", type=float, help="override conf pa_step")
    ap.add_argument("--x-start", type=float,
                    help="override conf pattern x_start (absolute mm)")
    ap.add_argument("--x-offset", type=float, default=0.0,
                    help="shift the whole pattern this much +X from conf "
                         "x_start (mm); applied on top of the default")
    ap.add_argument("--bed-mesh", default=None,
                    help="override conf bed_mesh profile (e.g. garolite)")
    ap.add_argument("--z-offset", type=float, default=None,
                    help="override conf z_offset applied via SET_GCODE_OFFSET "
                         "(0 clears any leftover plate offset)")
    ap.add_argument("--inline", action="store_true",
                    help="called from PRINT_START: skip heat/home/mesh, "
                         "printer already hot, homed and purged")
    ap.add_argument("--scan-only", action="store_true",
                    help="with --skip-pattern: scan the bed now instead of "
                         "loading frames from --out")
    args = ap.parse_args()

    cfg = load_conf(args.conf)
    os.makedirs(args.out, exist_ok=True)

    pas_coarse = pa_values(
        args.pa_start if args.pa_start is not None
        else cfg.getfloat("pattern", "pa_start"),
        args.pa_end if args.pa_end is not None
        else cfg.getfloat("pattern", "pa_end"),
        args.pa_step if args.pa_step is not None
        else cfg.getfloat("pattern", "pa_step"))
    x_pos = args.x_start if args.x_start is not None else cfg.getfloat("pattern", "x_start")
    x_pos += args.x_offset
    x_step = cfg.getfloat("pattern", "x_step_mm", fallback=5.0)
    max_retries = cfg.getint("pattern", "max_retries", fallback=2)
    max_good_score = cfg.getfloat("pattern", "max_good_score", fallback=0.22)
    do_fine = cfg.getboolean("pattern", "fine_pass", fallback=True) and not args.no_fine
    fine_span = cfg.getfloat("pattern", "fine_span", fallback=0.03)

    need_mr = (not args.skip_pattern) or args.scan_only
    mr = None
    if need_mr:
        from pa_nc.moonraker_client import Moonraker
        mr = Moonraker(cfg.get("connection", "moonraker_url",
                               fallback="http://localhost:7126"))

    passes_log = []
    best_pa = None
    best_i = -1
    scores = []

    if mr is not None:
        # User preference: nozzle LEDs on for the entire calibration run,
        # guaranteed off at the very end even on error/abort.
        mr.gcode("SET_NOZZLE_LEDS_ON")
    try:
        if args.skip_pattern:
            pat = build_pat(cfg, args, x_pos, pas_coarse, False)
            _, lines, _, _ = generate_pattern(pat)
            scan_dir = os.path.join(args.out, "scan")
            if args.scan_only:
                frames = run_scan(mr, cfg, lines, scan_dir)
            else:
                frames = []
                for f in sorted(os.listdir(scan_dir)):
                    if f.startswith("f_") and f.endswith(".jpg"):
                        y = float(f[2:-4])
                        frames.append((y, cv2.imread(os.path.join(scan_dir, f), 0)))
            scores, valid, best_pa, best_i, best_score = score_frames(
                frames, lines, pas_coarse, cfg, label="scan")
            passes_log.append({
                "stage": "scan", "x": x_pos, "pa_values": pas_coarse,
                "scores": scores, "best_pa": best_pa, "best_score": best_score,
            })
        else:
            # --- Stage 1: Coarse pass (+ X-index retries on poor read) ---
            coarse_ok = False
            for attempt in range(max_retries + 1):
                setup_mode = (False if args.inline else "full") if attempt == 0 else "reheat"
                pat = build_pat(cfg, args, x_pos, pas_coarse, setup_mode)
                if setup_mode == "full" and mr is not None:
                    # Skip homing/QGL for whatever the machine already did
                    # (PRINT_START always QGLs after homing: homed == leveled).
                    try:
                        pat["homed_axes"] = mr.query(["toolhead"])[
                            "toolhead"].get("homed_axes", "")
                    except Exception:
                        pass
                label = f"coarse-{attempt + 1}@X{x_pos:.0f}"
                print(f"[pa_nc] printing {label} ({len(pas_coarse)} lines, "
                      f"PA {pas_coarse[0]:.4f}..{pas_coarse[-1]:.4f})")
                lines = submit_pattern(mr, pat)
                # TODO(multi-tool): once the StealthChanger is live, toolchange
                # to the StealthBurner head here so its nozzle cam does the scan.
                if args.pattern_only:
                    print("[pa_nc] pattern printed; stopping for camera calibration")
                    return
                scan_dir = os.path.join(args.out, f"scan_{label}")
                ooze = pre_scan(mr, cfg, scan_dir)
                frames = run_scan(mr, cfg, lines, scan_dir)
                scores, valid, pa_cand, idx_cand, score_cand = score_frames(
                    frames, lines, pas_coarse, cfg, label=label)
                passes_log.append({
                    "stage": label, "x": x_pos, "pa_values": pas_coarse,
                    "scores": scores, "best_pa": pa_cand, "best_score": score_cand,
                    "ooze": ooze,
                })
                if pa_cand is not None:
                    best_pa, best_i = pa_cand, idx_cand
                if is_good_read(valid, len(pas_coarse), score_cand, max_good_score):
                    coarse_ok = True
                    break
                if attempt < max_retries:
                    print(f"[pa_nc] poor read (valid={valid}/{len(pas_coarse)}, "
                          f"best_score={score_cand:.4f} > {max_good_score}); "
                          f"indexing X +{x_step:.1f} mm and retrying")
                    x_pos += x_step

            # --- Stage 2: Tighter fine pass centered on coarse best_pa ---
            if do_fine and coarse_ok and best_pa is not None:
                x_pos += x_step
                lo = max(0.0, round(best_pa - 0.5 * fine_span, 5))
                hi = round(lo + fine_span, 5)
                n_lines = len(pas_coarse)
                fine_step = (hi - lo) / max(n_lines - 1, 1)
                pas_fine = pa_values(lo, hi, fine_step)
                pat_f = build_pat(cfg, args, x_pos, pas_fine, "reheat")
                label_f = f"fine@X{x_pos:.0f}"
                print(f"[pa_nc] printing {label_f} ({len(pas_fine)} lines, "
                      f"PA {pas_fine[0]:.4f}..{pas_fine[-1]:.4f})")
                lines_f = submit_pattern(mr, pat_f)
                scan_dir_f = os.path.join(args.out, f"scan_{label_f}")
                ooze_f = pre_scan(mr, cfg, scan_dir_f)
                frames_f = run_scan(mr, cfg, lines_f, scan_dir_f)
                scores_f, valid_f, pa_f, idx_f, score_f = score_frames(
                    frames_f, lines_f, pas_fine, cfg, label=label_f)
                passes_log.append({
                    "stage": label_f, "x": x_pos, "pa_values": pas_fine,
                    "scores": scores_f,
                    "best_pa": pa_f, "best_score": score_f, "ooze": ooze_f,
                })
                if is_good_read(valid_f, len(pas_fine), score_f, max_good_score) and pa_f is not None:
                    best_pa, best_i, scores = pa_f, idx_f, scores_f
                else:
                    print(f"[pa_nc] fine pass poor read (best_score={score_f:.4f}); "
                          f"keeping coarse PA={best_pa:.6f}")

        if best_pa is None:
            print("[pa_nc] ERROR: no valid PA could be determined")
            raise SystemExit(1)

        print(f"Best line: {best_i + 1}")
        print(f"Best pressure advance value: {best_pa:.6f}")

        # Record WHAT was calibrated: a PA winner is only meaningful with the
        # nozzle/temp it was measured on (PA is nozzle- and temp-dependent).
        meta = {
            "nozzle_diameter": args.nozzle_diameter or cfg.getfloat(
                "pattern", "nozzle_diameter", fallback=0.4),
            "hotend_temp": args.hotend_temp or cfg.getfloat(
                "pattern", "hotend_temp"),
            "bed_temp": args.bed_temp or cfg.getfloat("pattern", "bed_temp"),
        }
        with open(os.path.join(args.out, "result.json"), "w") as f:
            json.dump({"best_pa": best_pa, **meta, "passes": passes_log},
                      f, indent=2)

        if mr is not None and not args.no_apply:
            mr.gcode(f"SET_PRESSURE_ADVANCE ADVANCE={best_pa:.6f}")
            print(f"[pa_nc] applied SET_PRESSURE_ADVANCE ADVANCE={best_pa:.6f}")
        if mr is not None and not args.inline and not args.skip_pattern and not args.pattern_only:
            mr.gcode("TURN_OFF_HEATERS")
    finally:
        if mr is not None:
            try:
                # restore machine state: absolute XYZ + absolute extrusion
                # (pattern runs M83 relative-E; queued AFTER pattern drains)
                mr.gcode("G90\nM82\nSET_NOZZLE_LEDS_OFF", wait_complete=False)
            except Exception:
                pass  # never die inside finally (shutdown state 400s everything)


if __name__ == "__main__":
    main()
