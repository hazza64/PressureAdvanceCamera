"""Optical Z-contact detection for the Voron Tap + nozzle camera.

The camera rides the toolhead. While the carriage descends, the bed fills the
frame with growing magnification: every frame differs from its predecessor.
When the nozzle touches the bed the toolhead stops (it climbs the Tap rail
while the carriage keeps going), the camera goes dead still, and the
frame-to-frame difference collapses to the sensor/JPEG noise floor. The
freeze frame brackets contact within one frame interval; Z resolution is
approach_speed / frame_rate (1 mm/s at 30 fps = 0.033 mm).

Timing anchor (motion_report is a bonus cross-check, not the anchor): the
capture queues

    SET_NOZZLE_LEDS_ON ; G4 P<dwell_ms> ; G1 Z<stop> F<v*60>

as ONE block. The LED rising edge seen in the frames and the descent start
are rigidly coupled through Klipper's queue by exactly dwell_ms, and both
traverse the same camera pipeline, so the pipeline latency cancels:

    Z(t_recv) = Z_start - v * (t_recv - t_edge - dwell_s)

The endstop poller (query_endstops/status -> stepper_z, which IS the Tap opto
via probe:z_virtual_endstop) gives an independent monotonic timestamp for the
opto trigger; the model Z at that time must match the reference probe Z,
validating the latency cancellation across the whole capture.
"""

import numpy as np

DEFAULT_ROI = {"rows": (500, 1000), "cols": (100, 1820)}


def roi_slices(shape, roi=None):
    roi = roi or DEFAULT_ROI
    r0, r1 = roi["rows"]
    c0, c1 = roi["cols"]
    return (slice(max(0, r0), min(shape[0], r1)),
            slice(max(0, c0), min(shape[1], c1)))


def diff_series(frames, rs, cs):
    """Mean absolute gray difference between consecutive frames over the ROI.

    Element i compares frame i+1 against frame i, so it describes motion in
    the interval between their content times.
    """
    out = np.empty(len(frames) - 1, dtype=np.float64)
    prev = frames[0][rs, cs].astype(np.float32)
    for i in range(1, len(frames)):
        cur = frames[i][rs, cs].astype(np.float32)
        out[i - 1] = float(np.mean(np.abs(cur - prev)))
        prev = cur
    return out


def noise_floor(diffs, frac=0.2):
    """Median of the quietest 20% of diffs: robust still-scene noise level."""
    k = max(3, int(len(diffs) * frac))
    return float(np.median(np.partition(diffs, k)[:k]))


def led_edge(times, frames, rs, cs, min_jump=10.0):
    """Receive time of the nozzle-LED rising edge (brightness step).

    Raw frame-to-frame brightness derivative, no smoothing: SET_LED fires
    instantly (no neopixel fade), so the step is <1 frame sharp. Smoothing
    a step spreads it into a derivative plateau whose argmax noise picks
    with a one-frame bias — measured in the synthetic test. ROI-mean
    brightness noise averages to ~0.001 gray, so the peak is unambiguous.
    Returns (t_edge, jump) or (None, jump) when no credible edge exists.
    """
    bright = np.array([float(np.mean(f[rs, cs])) for f in frames])
    if len(bright) < 6:
        return None, 0.0
    d = np.diff(bright)
    i = int(np.argmax(d))
    if d[i] < min_jump:
        return None, float(d[i])
    return float(times[i + 1]), float(d[i])


def detect_freeze(diffs, k=6.0, min_abs=0.4, freeze_frames=4, pre_motion=5):
    """Find where consecutive-frame motion stops.

    Two-pass: a global noise floor (median of the quietest 20% of the whole
    series — the still window dominates it) finds a candidate freeze, then
    the noise floor is re-measured INSIDE the still window and detection
    re-run with k*noise_floor, tying the threshold to this capture's actual
    sensor/JPEG noise. An absolute floor alone cannot work: still-scene
    noise from a locked-exposure JPEG stream is itself ~1 gray level.

    Returns dict(ok, i_freeze, threshold, noise, ringing). i_freeze is the
    index of the first frame of the still run: contact happened between the
    content times of frames i_freeze-1 and i_freeze.
    """
    def scan(thr):
        for i in range(pre_motion, len(diffs) - freeze_frames + 1):
            if (np.all(diffs[i - pre_motion:i] > thr)
                    and np.all(diffs[i:i + freeze_frames] < thr)):
                return i
        return None

    thr1 = max(4.0 * noise_floor(diffs), min_abs)
    i = scan(thr1)
    if i is None:
        return dict(ok=False,
                    reason="no motion->still transition below global noise "
                           f"floor ({thr1:.2f}); bed motion never visible?")
    noise = noise_floor(diffs[i:])
    thr = max(k * noise, min_abs)
    i = scan(thr)
    if i is None:
        return dict(ok=False,
                    reason=f"no transition above tuned threshold {thr:.2f} "
                           f"(noise {noise:.2f})")
    return dict(ok=True, i_freeze=i, threshold=thr, noise=noise,
                ringing=float(np.max(diffs[i:i + freeze_frames])))


def contact_z(times, i_freeze, z_start, v_mm_s, t_edge, dwell_s):
    """Z bracket of the contact event from the freeze bracket.

    Contact happened between the content times of frames i_freeze-1 (last
    frame showing motion) and i_freeze (first still frame). Z decreases with
    time, so the earlier frame gives the upper bound.
    """
    def z_at(t_recv):
        return z_start - v_mm_s * (t_recv - t_edge - dwell_s)

    z_hi = z_at(times[i_freeze - 1])
    z_lo = z_at(times[i_freeze])
    return dict(z_hi=z_hi, z_lo=z_lo, z=0.5 * (z_hi + z_lo),
                half=abs(z_hi - z_lo) / 2.0)


def analyze_capture(meta, frames, times, endstop_events, motion_hist=None,
                    roi=None, drift_tol=0.05):
    """Full offline pipeline over one capture. Returns a report dict."""
    rs, cs = roi_slices(frames[0].shape, roi)
    dwell = meta["dwell_s"]
    v = meta["v_mm_s"]
    z_start = meta["z_start"]

    t_edge, jump = led_edge(times, frames, rs, cs)
    if t_edge is None:
        return dict(ok=False, reason=f"LED edge not found (jump {jump:.1f})")

    diffs = diff_series(frames, rs, cs)
    det = detect_freeze(diffs)
    if not det["ok"]:
        return dict(ok=False, reason=det["reason"], t_edge=t_edge,
                    jump=jump, diffs=diffs)

    cz = contact_z(times, det["i_freeze"], z_start, v, t_edge, dwell)
    rep = dict(ok=True, t_edge=t_edge, jump=jump, diffs=diffs, det=det,
               contact=cz)

    # Pin the pipeline latency L from the motion_report history: the descent
    # start seen by the poller (real clock) is t_edge - L + dwell in frame
    # terms, so L = t_edge + dwell - t_descent_start.
    t_ds = None
    if motion_hist and len(motion_hist) >= 20:
        ht = [h[0] for h in motion_hist]
        hz = [h[1] for h in motion_hist]
        z0 = hz[0]
        t_ds = next((ht[i] for i in range(1, len(ht))
                     if hz[i] < z0 - 0.01), None)

    # Cross-check 1: the Tap opto (stepper_z via probe:z_virtual_endstop) is
    # polled on the real clock; the descent start in the motion history is
    # on the same clock, so the opto trigger Z needs no latency term at all:
    #   z_opto = z_start - v * (t_trig - t_ds)
    # It must match the reference probe Z; a mismatch means the descent was
    # not constant-speed or the poller starved.
    trig = [t for t, st in endstop_events if st == "TRIGGERED"]
    if trig and t_ds is not None:
        t_trig = trig[0]
        zo = z_start - v * (t_trig - t_ds)
        rep["opto"] = dict(t_trig=t_trig, z_model=zo, z_ref=meta["z_ref"],
                           drift=zo - meta["z_ref"],
                           ok=abs(zo - meta["z_ref"]) <= drift_tol,
                           lift_plus_squish=v * (t_trig - t_ds) - (z_start - cz["z"]))
    elif trig:
        # No motion history: fall back to the frame clock; uncertain by v*L
        # (~0.1 mm) so only usable as a gross check.
        t_trig = trig[0]
        zo = z_start - v * (t_trig - t_edge - dwell)
        rep["opto"] = dict(t_trig=t_trig, z_model=zo, z_ref=meta["z_ref"],
                           drift=zo - meta["z_ref"], ok=False,
                           note="no motion history: v*L uncertainty")
    else:
        rep["opto"] = None

    # Cross-check 2: independent contact Z from the measured motion history
    # (a raw G1 descent IS tracked by the toolhead trapq, unlike homing
    # moves): map the freeze frame's content time into the poller clock and
    # read live_z there.
    if t_ds is not None:
        lat = t_edge + dwell - t_ds
        tc = times[det["i_freeze"]] - lat
        i = min(range(len(ht)), key=lambda i: abs(ht[i] - tc))
        rep["motion_check"] = dict(pipeline_latency_s=lat, t_content=tc,
                                   z_hist=hz[i], z_model=cz["z"],
                                   delta=hz[i] - cz["z"])
    return rep
