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
    from pa_nc.moonraker import capture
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
    mr.gcode(f"G1 Z{z} F300\nM400")
    os.makedirs(scan_dir, exist_ok=True)
    frames = []
    y = y_lo - margin
    while y <= y_hi + margin:
        mr.move(x=x - dx, y=y - dy, speed=60)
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
    mr.gcode(f"SET_NOZZLE_LEDS_OFF\nG1 Z{z} F300\nG1 X{x - dx:.2f} Y{y_start - dy:.2f} F3600\nM400")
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


class LiveRecorder:
    """EXPERIMENTAL (--live): record band crops + nozzle Y during printing.

    Measures the bead at the deposition point while the line is being
    printed, instead of on the post-print sweep. The camera is toolhead
    mounted, so the deposition point is stationary in frame; whether it
    actually sits on the fixed focal arc at extrusion height is the open
    question this experiment answers. Only the band crop is kept per frame
    (~14 KB) so a multi-minute lines block stays RAM-cheap.
    """

    def __init__(self, cfg, mr):
        snap = cfg.get("camera", "snapshot_url")
        self.stream_url = snap.replace("?action=snapshot", "?action=stream")
        self.mr = mr
        self.latency = cfg.getfloat("scan", "cam_latency_s", fallback=0.10)
        self.top = cfg.getint("camera", "measure_row_top", fallback=0)
        self.bot = cfg.getint("camera", "measure_row_bottom", fallback=0)
        self.cx = cfg.getint("camera", "search_center_x", fallback=0)
        self.hw = cfg.getint("camera", "search_halfwidth", fallback=0)
        self.ppm = cfg.getfloat("camera", "px_per_mm")
        self.raw = []       # (monotonic_t, band crop uint8)
        self.hist = []      # (monotonic_t, nozzle_y)
        self._rec = threading.Event()
        self._stop = threading.Event()
        self.cap = None
        self.th = None
        self.ph = None

    def start(self):
        self.cap = cv2.VideoCapture(self.stream_url)
        if not self.cap.isOpened():
            self.cap = None
            print("[pa_nc] live: stream open failed; live recording disabled")
            return False
        self.th = threading.Thread(target=self._reader, daemon=True)
        self.ph = threading.Thread(target=self._poller, daemon=True)
        self.th.start()
        self.ph.start()
        time.sleep(0.25)  # drain stale buffered frames
        self._rec.set()
        return True

    def _reader(self):
        while not self._stop.is_set():
            ok, bgr = self.cap.read()
            if not ok:
                continue
            if self._rec.is_set():
                t = time.monotonic()
                g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
                self.raw.append((t, g[self.top:self.bot,
                                      self.cx - self.hw:self.cx + self.hw].copy()))

    def _poller(self):
        import requests as _rq
        s = _rq.Session()
        base = self.mr.base
        while not self._stop.is_set():
            try:
                ta = time.monotonic()
                r = s.get(f"{base}/printer/objects/query",
                          params={"motion_report": ""}, timeout=2)
                tb = time.monotonic()
                r.raise_for_status()
                lp = r.json()["result"]["status"]["motion_report"]["live_position"]
                self.hist.append((0.5 * (ta + tb), lp[1]))
            except Exception:
                pass
            time.sleep(0.02)

    def stop(self):
        if self.cap is None:
            return self
        self._rec.clear()
        self._stop.set()
        time.sleep(0.1)
        self.th.join(timeout=2.0)
        self.ph.join(timeout=2.0)
        self.cap.release()
        self.cap = None
        self.hist.sort()
        return self

    def samples(self):
        """[(nozzle_y, width_mm)] — bead y before the window-offset shift is
        recovered by compare_live()."""
        if not self.raw or len(self.hist) < 10:
            return []
        ht = [h[0] for h in self.hist]
        hy = [h[1] for h in self.hist]
        band_rows = (0, self.bot - self.top)
        out = []
        for t, crop in self.raw:
            tm = t - self.latency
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
            m = analyzer.measure_width(crop, band_rows, self.hw, self.hw, self.ppm)
            if m["ok"]:
                out.append((float(y), m["width_mm"]))
        return out


def compare_live(rec, frames, lines, pas, cfg, sweep_scores, sweep_best_pa, label=""):
    """Correlate the live (during-print) trace against the sweep profile.

    The bead visible in the window at frame time was deposited when the
    nozzle sat d mm behind the window; d (plus any residual latency error)
    is recovered by cross-correlating the live width trace against the
    sweep width trace. Then score each line from live data and compare
    rankings with the sweep scores.
    """
    samples = rec.samples()
    tag = f"[{label}] " if label else ""
    if len(samples) < 100:
        print(f"[pa_nc] live: only {len(samples)} usable samples — inconclusive")
        return None
    prof_all = analyzer.profile_from_frames(
        frames,
        (cfg.getint("camera", "measure_row_top"),
         cfg.getint("camera", "measure_row_bottom")),
        cfg.getint("camera", "search_center_x"),
        cfg.getint("camera", "search_halfwidth"),
        cfg.getfloat("camera", "px_per_mm"))
    if len(prof_all) < 100:
        print(f"[pa_nc] live: sweep profile too sparse to correlate")
        return None
    sy = np.array([p[0] for p in prof_all])
    sw = np.array([p[1] for p in prof_all])
    ly = np.array([s[0] for s in samples])
    lw = np.array([s[1] for s in samples])
    best_s, best_c = 0.0, -2.0
    for s in np.arange(-2.0, 25.0, 0.5):
        wi = np.interp(ly + s, sy, sw, left=np.nan, right=np.nan)
        m = np.isfinite(wi)
        if m.sum() < 50:
            continue
        c = float(np.corrcoef(lw[m], wi[m])[0, 1])
        if c > best_c:
            best_c, best_s = c, float(s)
    print(f"[pa_nc] live {tag}vs sweep: {len(samples)} samples, "
          f"window offset {best_s:+.1f} mm, corr={best_c:.3f}")
    live_scores = []
    for i, pa in enumerate(pas):
        _, ly0, ly1, t1, t2 = lines[i]
        prof_i = [(y + best_s, w) for y, w in samples
                  if (ly0 + 2.0) <= (y + best_s) <= (ly1 - 2.0)]
        if len(prof_i) < 60:
            live_scores.append(float("inf"))
        else:
            live_scores.append(analyzer.score_line(prof_i, (t1, t2)))
    print(f"[pa_nc] live {tag}sweep comparison:")
    print("      PA      sweep      live")
    for pa, s_sw, s_lv in zip(pas, [float(x) for x in sweep_scores], live_scores):
        print(f"   {pa:.4f}   {s_sw:8.4f}   {s_lv:8.4f}")
    live_pa = None
    if any(math.isfinite(s) for s in live_scores):
        live_pa, _ = analyzer.pick_best_pa(live_scores, pas)
    print(f"[pa_nc] live best PA={live_pa} (sweep best PA={sweep_best_pa})")
    return {"shift_mm": best_s, "corr": best_c, "n_samples": len(samples),
            "scores": live_scores, "best_pa": live_pa}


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


def submit_pattern(mr, pat, recorder=None):
    """Split pattern gcode into heat / home+mesh+purge / print lines by
    command markers (not positional indices) and submit each fire-and-forget
    so no single HTTP request outlives the 60 s nginx proxy_read_timeout.
    The lines block carries the completion watermark; wait_idle() polls it.
    recorder: optional LiveRecorder started just before the lines block.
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
    if setup is True or setup == "full":
        setup_s = 420.0     # cold bed heat + homing + QGL + hotend soak
    elif setup == "reheat":
        setup_s = 90.0      # hotend reheat + wipe + prime
    else:
        setup_s = 0.0
    if setup is True or setup in ("full", "reheat"):
        setup_s += 150.0    # tail park: cool-to-155 wait + wipe (in lines blk)
    if heat:
        mr.gcode(heat, wait_complete=False)
    if home:
        mr.gcode(home, wait_complete=False)
    if recorder is not None and not recorder.start():
        recorder = None
    wm = mr.gcode(lines_g, wait_complete=False,
                  expect_s=setup_s + dur + 30.0)
    mr.wait_idle(watermark=wm)
    if recorder is not None:
        recorder.stop()
    return lines


def build_pat(cfg, args, x_pos, pas, setup_mode, live=False):
    # Live mode prints slower by default: the PA bulge amplitude scales with
    # the speed swing (still >> noise at 5/40), and lower speed means denser
    # frame sampling of the fast segment, less ramp vibration, and a more
    # relaxed melt pool closer to what the sweep measures afterwards.
    slow = (cfg.getfloat("pattern", "live_slow_speed", fallback=5.0) if live
            else cfg.getfloat("pattern", "slow_speed", fallback=10))
    fast = (cfg.getfloat("pattern", "live_fast_speed", fallback=40.0) if live
            else cfg.getfloat("pattern", "fast_speed", fallback=100))
    return {
        "x_start": x_pos,
        "y_start": cfg.getfloat("pattern", "y_start"),
        "y_end": cfg.getfloat("pattern", "y_end", fallback=280.0),
        "line_length": cfg.getfloat("pattern", "line_length", fallback=0.0),
        "line_gap": cfg.getfloat("pattern", "line_gap", fallback=2.0),
        "pa_values": pas,
        "slow_speed": slow,
        "fast_speed": fast,
        "hotend_temp": args.hotend_temp or cfg.getfloat("pattern", "hotend_temp"),
        "bed_temp": args.bed_temp or cfg.getfloat("pattern", "bed_temp"),
        "bed_mesh": cfg.get("pattern", "bed_mesh", fallback=""),
        "z_offset": cfg.getfloat("pattern", "z_offset", fallback=0.0),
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
    ap.add_argument("--inline", action="store_true",
                    help="called from PRINT_START: skip heat/home/mesh, "
                         "printer already hot, homed and purged")
    ap.add_argument("--scan-only", action="store_true",
                    help="with --skip-pattern: scan the bed now instead of "
                         "loading frames from --out")
    ap.add_argument("--live", action="store_true",
                    help="EXPERIMENTAL: also measure the bead at the "
                         "deposition point during printing and compare with "
                         "the sweep (focus at extrusion height unverified)")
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
    live_on = args.live or cfg.getboolean("scan", "live_measure", fallback=False)

    need_mr = (not args.skip_pattern) or args.scan_only
    mr = None
    if need_mr:
        from pa_nc.moonraker import Moonraker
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
                pat = build_pat(cfg, args, x_pos, pas_coarse, setup_mode, live=live_on)
                label = f"coarse-{attempt + 1}@X{x_pos:.0f}"
                print(f"[pa_nc] printing {label} ({len(pas_coarse)} lines, "
                      f"PA {pas_coarse[0]:.4f}..{pas_coarse[-1]:.4f})")
                rec = LiveRecorder(cfg, mr) if live_on else None
                lines = submit_pattern(mr, pat, rec)
                # TODO(multi-tool): once the StealthChanger is live, toolchange
                # to the StealthBurner head here so its nozzle cam does the scan.
                if args.pattern_only:
                    print("[pa_nc] pattern printed; stopping for camera calibration")
                    return
                scan_dir = os.path.join(args.out, f"scan_{label}")
                frames = run_scan(mr, cfg, lines, scan_dir)
                scores, valid, pa_cand, idx_cand, score_cand = score_frames(
                    frames, lines, pas_coarse, cfg, label=label)
                passes_log.append({
                    "stage": label, "x": x_pos, "pa_values": pas_coarse,
                    "scores": scores, "best_pa": pa_cand, "best_score": score_cand,
                })
                if rec is not None and rec.raw:
                    passes_log[-1]["live"] = compare_live(
                        rec, frames, lines, pas_coarse, cfg,
                        scores, pa_cand, label=label)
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
                pat_f = build_pat(cfg, args, x_pos, pas_fine, "reheat", live=live_on)
                label_f = f"fine@X{x_pos:.0f}"
                print(f"[pa_nc] printing {label_f} ({len(pas_fine)} lines, "
                      f"PA {pas_fine[0]:.4f}..{pas_fine[-1]:.4f})")
                rec_f = LiveRecorder(cfg, mr) if live_on else None
                lines_f = submit_pattern(mr, pat_f, rec_f)
                scan_dir_f = os.path.join(args.out, f"scan_{label_f}")
                frames_f = run_scan(mr, cfg, lines_f, scan_dir_f)
                scores_f, valid_f, pa_f, idx_f, score_f = score_frames(
                    frames_f, lines_f, pas_fine, cfg, label=label_f)
                passes_log.append({
                    "stage": label_f, "x": x_pos, "pa_values": pas_fine,
                    "scores": scores_f, "best_pa": pa_f, "best_score": score_f,
                })
                if rec_f is not None and rec_f.raw:
                    passes_log[-1]["live"] = compare_live(
                        rec_f, frames_f, lines_f, pas_fine, cfg,
                        scores_f, pa_f, label=label_f)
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

        with open(os.path.join(args.out, "result.json"), "w") as f:
            json.dump({"best_pa": best_pa, "passes": passes_log}, f, indent=2)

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
