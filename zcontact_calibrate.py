#!/usr/bin/env python3
"""Optical Z-contact calibration capture for the Voron Tap + nozzle cam.

Descends the carriage at a constant speed through the expected contact zone
while streaming nozzle-cam frames, then detects the frame where the bed
stops moving: the toolhead has landed on the bed and climbs its Tap rail
while the carriage keeps going, so the camera goes dead still. Detection and
timing math live in pa_nc/zcontact.py; run --analyze on a saved capture to
re-run detection offline without touching the machine.

Sequence (all timing-critical commands queued as ONE gcode block):
    SET_NOZZLE_LEDS_OFF ; G4 P500 ; SET_NOZZLE_LEDS_ON ; G4 P<dwell>
    ; G1 Z<z_ref-overtravel> F<v*60> ; M400
The LED edge visible in the frames is rigidly coupled to the descent start
by the dwell, so camera pipeline latency cancels out of the Z mapping.
Cross-checks: the Tap opto state polled via /printer/query_endstops/status
(stepper_z = probe:z_virtual_endstop) and motion_report live_z history.

Run ON THE PI (v4l2 control lock + local stream). Machine motion: --capture
moves the printer; --analyze and --dry-run do not (dry-run only blinks LEDs
and reads the still stream).
"""

import argparse
import json
import os
import re
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

from pa_nc.moonraker_client import Moonraker
from pa_nc import zcontact

CAM_NAME = "3DO NOZZLE CAMERA"
# v4l2 controls we must lock for frame differencing and restore afterwards
AE_CTRL = "auto_exposure"
AE_MODE_MANUAL, AE_MODE_APERTURE = 1, 3


def find_video_device():
    out = subprocess.run(["v4l2-ctl", "--list-devices"],
                         capture_output=True, text=True).stdout
    lines = out.splitlines()
    for i, line in enumerate(lines):
        if CAM_NAME.lower() in line.lower():
            for nxt in lines[i + 1:]:
                m = re.match(r"\s+(/dev/video\d+)", nxt)
                if m:
                    return m.group(1)
            break
    raise RuntimeError(f"{CAM_NAME} video device not found")


def get_ctrls(dev, names):
    out = subprocess.run(["v4l2-ctl", "-d", dev, "--list-ctrls"],
                         capture_output=True, text=True).stdout
    vals = {}
    for line in out.splitlines():
        m = re.match(r"\s+(\w+) .*value=(-?\d+)", line)
        if m and m.group(1) in names:
            vals[m.group(1)] = int(m.group(2))
    return vals


def set_ctrls(dev, pairs):
    arg = ",".join(f"{k}={v}" for k, v in pairs.items())
    r = subprocess.run(["v4l2-ctl", "-d", dev, "-c", arg],
                       capture_output=True, text=True)
    if r.returncode != 0:
        print(f"[zcontact] v4l2 set failed: {r.stderr.strip()}")
    return r.returncode == 0


def live_z(mr):
    st = mr.query(["motion_report"])
    return st["motion_report"]["live_position"][2]


def live_xy(mr):
    st = mr.query(["motion_report"])
    lp = st["motion_report"]["live_position"]
    return lp[0], lp[1]


def capture(args):
    mr = Moonraker(args.moonraker)
    state = mr.query(["print_stats"]).get("print_stats", {}).get("state")
    if state in ("error", "cancelled"):
        raise SystemExit(f"printer state is {state!r}; fix that first")

    dev = find_video_device()
    ctrl_names = {"auto_exposure", "exposure_time_absolute",
                  "white_balance_automatic", "white_balance_temperature",
                  "focus_automatic_continuous"}
    ctrls_before = get_ctrls(dev, ctrl_names)
    print(f"[zcontact] camera {dev} controls before: {ctrls_before}")

    mr.gcode("G90\nM220 S100")
    mr.ensure_homed()

    # Reference probe: config defaults (multi-sample). Start low: nginx kills
    # blocking gcode/script requests at ~60 s and 5 samples from full height
    # can exceed that. After PROBE the carriage sits AT the trigger Z
    # (Klipper does not lift after the last sample), so live_z is the
    # trigger Z directly.
    mr.gcode("G1 Z6 F1200\nM400")
    print("[zcontact] reference PROBE (config speed/samples)...")
    mr.gcode("PROBE\nM400")
    z_ref = live_z(mr)
    x, y = live_xy(mr)
    z_start = z_ref + args.approach
    z_stop = z_ref - args.overtravel
    print(f"[zcontact] trigger Z={z_ref:.3f} at X{x:.1f} Y{y:.1f}; "
          f"descent {z_start:.3f} -> {z_stop:.3f} at {args.speed} mm/s")

    mr.gcode(f"G1 Z{z_start:.3f} F1200\nM400")
    # Light the scene, let AE settle at working height, then lock exposure,
    # white balance and autofocus: brightness drift reads as motion.
    mr.gcode("SET_NOZZLE_LEDS_ON")
    time.sleep(1.0)
    settled = get_ctrls(dev, ctrl_names)
    lock = {"auto_exposure": AE_MODE_MANUAL,
            "exposure_time_absolute": settled["exposure_time_absolute"],
            "white_balance_automatic": 0,
            "white_balance_temperature": settled["white_balance_temperature"],
            "focus_automatic_continuous": 0}
    set_ctrls(dev, lock)
    print(f"[zcontact] camera locked: {lock}")
    time.sleep(0.5)

    cap = cv2.VideoCapture(args.stream)
    if not cap.isOpened():
        raise SystemExit(f"cannot open stream {args.stream}")

    raw = []            # (monotonic_t, gray_frame)
    hist = []           # (monotonic_t, live_z) from motion_report
    estops = []         # (monotonic_t, stepper_z endstop state)
    recording = threading.Event()
    stop = threading.Event()

    def reader():
        while not stop.is_set():
            ok, bgr = cap.read()
            if not ok:
                continue
            if recording.is_set():
                t = time.monotonic()
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) \
                    if bgr.ndim == 3 else bgr
                raw.append((t, gray))

    def poller():
        import requests as _rq
        s = _rq.Session()
        base = mr.base
        while not stop.is_set():
            ta = time.monotonic()
            try:
                r = s.get(f"{base}/printer/query_endstops/status", timeout=2)
                st = r.json()["result"]["stepper_z"]
                estops.append((time.monotonic(), st))
            except Exception:
                pass
            try:
                r = s.get(f"{base}/printer/objects/query",
                          params={"motion_report": ""}, timeout=2)
                lp = r.json()["result"]["status"]["motion_report"]["live_position"]
                hist.append((0.5 * (ta + time.monotonic()), lp[2]))
            except Exception:
                pass
            time.sleep(0.005)

    th = threading.Thread(target=reader, daemon=True)
    ph = threading.Thread(target=poller, daemon=True)
    th.start()
    ph.start()

    dwell_ms = int(args.dwell * 1000)
    expect = 0.5 + args.dwell + (args.approach + args.overtravel) / args.speed
    try:
        time.sleep(0.3)  # drain stale buffered frames before recording
        recording.set()
        # ONE block: LED edge and descent start are coupled at the queue.
        mr.gcode(
            f"SET_NOZZLE_LEDS_OFF\nG4 P500\nSET_NOZZLE_LEDS_ON\n"
            f"G4 P{dwell_ms}\nG1 Z{z_stop:.3f} F{args.speed * 60:.0f}\nM400",
            wait_complete=False, expect_s=expect)
        t0 = time.monotonic()
        # Wait until the carriage reaches the commanded stop (live_z settles)
        while time.monotonic() - t0 < expect + 10.0:
            time.sleep(0.2)
            if hist and abs(hist[-1][1] - z_stop) < 0.01:
                break
        time.sleep(0.4)
        recording.clear()
    finally:
        stop.set()
        th.join(timeout=2.0)
        ph.join(timeout=2.0)
        cap.release()

    # Raise, let the magnet re-dock the toolhead, re-home Z honestly.
    print("[zcontact] raising Z, re-homing Z, restoring camera/LEDs...")
    mr.gcode(f"G1 Z{z_start:.3f} F1200\nM400\nG28 Z\nSET_NOZZLE_LEDS_OFF")
    restore = {"auto_exposure": ctrls_before.get("auto_exposure", AE_MODE_APERTURE),
               "white_balance_automatic": 1,
               "focus_automatic_continuous": 1}
    set_ctrls(dev, restore)

    if not raw:
        raise SystemExit("no frames captured — check stream URL / crowsnest")

    os.makedirs(args.out, exist_ok=True)
    times = [t for t, _ in raw]
    frames = [g for _, g in raw]
    fps = len(frames) / max(times[-1] - times[0], 1e-6)
    meta = dict(z_ref=z_ref, z_start=z_start, z_stop=z_stop,
                v_mm_s=args.speed,
                # descent starts dwell_s after the LED edge (LED_ON -> G4 -> G1)
                dwell_s=args.dwell,
                x=x, y=y, fps=fps, n_frames=len(frames),
                capture_t0=times[0],
                camera_controls_before=ctrls_before,
                camera_controls_locked=lock)
    for i, g in enumerate(frames):
        cv2.imwrite(os.path.join(args.out, f"f_{i:04d}.jpg"), g,
                    [cv2.IMWRITE_JPEG_QUALITY, 90])
    with open(os.path.join(args.out, "meta.json"), "w") as f:
        json.dump(meta, f, indent=1)
    with open(os.path.join(args.out, "times.json"), "w") as f:
        json.dump(times, f)
    with open(os.path.join(args.out, "endstops.json"), "w") as f:
        json.dump(estops, f)
    with open(os.path.join(args.out, "motion_hist.json"), "w") as f:
        json.dump(hist, f)
    print(f"[zcontact] saved {len(frames)} frames ({fps:.1f} fps) to {args.out}")
    report(args.out, frames=frames, times=times, estops=estops, hist=hist)


def report(outdir, frames=None, times=None, estops=None, hist=None):
    if frames is None:
        with open(os.path.join(outdir, "meta.json")) as f:
            meta = json.load(f)
        paths = sorted(p for p in os.listdir(outdir) if p.startswith("f_"))
        frames = [cv2.imread(os.path.join(outdir, p), cv2.IMREAD_GRAYSCALE)
                  for p in paths]
        times = None  # receive times are only in meta for offline replay
        # Offline: reconstruct receive times from capture_t0 + index/fps is
        # wrong (jitter); require the sidecar saved by capture().
        with open(os.path.join(outdir, "times.json")) as f:
            times = json.load(f)
        with open(os.path.join(outdir, "endstops.json")) as f:
            estops = json.load(f)
        with open(os.path.join(outdir, "motion_hist.json")) as f:
            hist = json.load(f)
    else:
        with open(os.path.join(outdir, "meta.json")) as f:
            meta = json.load(f)

    rep = zcontact.analyze_capture(meta, frames, times, estops, hist)
    print("=" * 60)
    if not rep.get("ok"):
        print(f"[zcontact] FAILED: {rep.get('reason')}")
        return rep
    det, cz = rep["det"], rep["contact"]
    print(f"[zcontact] LED edge: frame t={rep['t_edge']:.3f} "
          f"(jump {rep['jump']:.0f} gray)")
    print(f"[zcontact] noise floor {det['noise']:.2f} gray, "
          f"threshold {det['threshold']:.2f}, ringing {det['ringing']:.2f}")
    print(f"[zcontact] FREEZE at frame {det['i_freeze']}: "
          f"contact Z = {cz['z']:.3f} +/- {cz['half']:.3f} mm "
          f"(bracket {cz['z_lo']:.3f} .. {cz['z_hi']:.3f})")
    o = rep.get("opto")
    if o:
        flag = "OK" if o["ok"] else "DRIFT — latency cancellation suspect"
        print(f"[zcontact] opto cross-check: model Z at trigger "
              f"{o['z_model']:.3f} vs ref {o['z_ref']:.3f} "
              f"(drift {o['drift']:+.3f} mm) [{flag}]")
        print(f"[zcontact] lift-to-opto + squish = "
              f"{o['lift_plus_squish']:.3f} mm")
    else:
        print("[zcontact] WARNING: no opto trigger seen in endstop poll")
    mc = rep.get("motion_check")
    if mc:
        print(f"[zcontact] motion_report cross-check: pipeline latency "
              f"{mc['pipeline_latency_s'] * 1000:.0f} ms, Z at freeze "
              f"{mc['z_hist']:.3f} vs model {mc['z_model']:.3f} "
              f"(delta {mc['delta']:+.3f})")
    np.savetxt(os.path.join(outdir, "diffs.csv"), rep["diffs"], delimiter=",")
    rs, cs = zcontact.roi_slices(frames[0].shape)
    for tag, idx in (("pre", det["i_freeze"] - 1), ("post", det["i_freeze"])):
        ann = cv2.cvtColor(frames[idx], cv2.COLOR_GRAY2BGR)
        cv2.rectangle(ann, (cs.start, rs.start), (cs.stop, rs.stop),
                      (0, 0, 255), 3)
        cv2.putText(ann, f"{tag} i={idx}", (cs.start, rs.start - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
        cv2.imwrite(os.path.join(outdir, f"edge_{tag}.jpg"), ann)
    with open(os.path.join(outdir, "report.json"), "w") as f:
        json.dump({k: v for k, v in rep.items() if k != "diffs"},
                  f, indent=1, default=float)
    return rep


def dry_run(args):
    """No motion: lock camera at current position, 3 s still capture,
    report the still-scene noise floor and stream health."""
    dev = find_video_device()
    cap = cv2.VideoCapture(args.stream)
    if not cap.isOpened():
        raise SystemExit(f"cannot open stream {args.stream}")
    frames, times = [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        ok, bgr = cap.read()
        if not ok:
            continue
        frames.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        times.append(time.monotonic())
    cap.release()
    fps = len(frames) / max(times[-1] - times[0], 1e-6)
    rs, cs = zcontact.roi_slices(frames[0].shape)
    d = zcontact.diff_series(frames, rs, cs)
    print(f"[zcontact] dry run: {len(frames)} frames at {fps:.1f} fps, "
          f"shape {frames[0].shape}")
    print(f"[zcontact] still-scene noise floor = "
          f"{zcontact.noise_floor(d):.2f} gray (median of diffs: "
          f"{np.median(d):.2f}, max: {np.max(d):.2f})")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--moonraker", default="http://127.0.0.1")
    ap.add_argument("--stream",
                    default="http://127.0.0.1:8081/?action=stream")
    ap.add_argument("--out", default=os.path.expanduser(
        "~/printer_data/gcodes/zcontact"))
    ap.add_argument("--speed", type=float, default=1.0,
                    help="descent mm/s (resolution = speed/frame_rate)")
    ap.add_argument("--approach", type=float, default=6.0,
                    help="mm above trigger Z to start the slow descent")
    ap.add_argument("--overtravel", type=float, default=0.3,
                    help="mm to command past trigger Z (toolhead climbs "
                         "the Tap rail this far past the opto; keep small)")
    ap.add_argument("--dwell", type=float, default=2.0,
                    help="s between LED edge and descent start")
    ap.add_argument("--analyze", metavar="DIR",
                    help="re-run detection on a saved capture, no motion")
    ap.add_argument("--dry-run", action="store_true",
                    help="still-scene noise check only, no motion")
    args = ap.parse_args()
    if args.analyze:
        report(args.analyze)
    elif args.dry_run:
        dry_run(args)
    else:
        capture(args)


if __name__ == "__main__":
    sys.exit(main())
