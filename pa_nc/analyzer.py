"""Bead-width analysis for nozzle-camera PA calibration.

Core idea (the fork's whole trick): the nozzle cam has a fixed pose relative
to the nozzle. When the head scans along Y, a printed line that runs along Y
passes through a FIXED row band of the image. Measuring the bead's horizontal
extent at that fixed band gives width-vs-position along the line at constant
scale and constant focus -- no homography, no distortion correction.
"""

import numpy as np

try:
    import cv2
except ImportError:  # allow importing pattern/scoring without cv2
    cv2 = None


def measure_width(gray, band_rows, center_col, halfwidth, px_per_mm,
                  polarity="auto", smooth_px=3.0,
                  min_width_mm=0.15, max_width_mm=2.0):
    """Measure bead width at a fixed row band of one frame.

    gray        : HxW uint8 grayscale frame
    band_rows   : (r0, r1) rows to average over (the 'certain height')
    center_col  : expected bead center column in the image
    halfwidth   : search window half-width in px around center_col
    px_per_mm   : pixel scale at the measurement band
    polarity    : 'bright', 'dark' or 'auto' (bead vs plate)
    Returns dict(width_mm, left_px, right_px, contrast, ok)
    """
    r0, r1 = band_rows
    c0, c1 = center_col - halfwidth, center_col + halfwidth
    band = gray[r0:r1, c0:c1].astype(np.float64)
    if band.size == 0:
        return {"ok": False, "width_mm": float("nan")}

    # Median across rows: robust to plate speckle (textured PEI)
    prof = np.median(band, axis=0)
    k = int(smooth_px) | 1
    prof = cv2.GaussianBlur(prof.reshape(1, -1), (k, 1), 0).ravel() \
        if cv2 else prof

    # Auto polarity: is the middle brighter than the edges?
    edge = np.median(np.concatenate([prof[:4], prof[-4:]]))
    mid = np.median(prof[len(prof) // 2 - 4:len(prof) // 2 + 4])
    invert = (mid < edge) if polarity == "auto" else (polarity == "dark")
    if invert:
        prof = 255.0 - prof

    grad = np.gradient(prof)
    n = len(prof)

    def refine(arr, idx):
        """Parabolic sub-pixel peak refinement."""
        if 0 < idx < len(arr) - 1:
            a, b, c = arr[idx - 1], arr[idx], arr[idx + 1]
            denom = (a - 2 * b + c)
            d = 0.5 * (a - c) / denom if abs(denom) > 1e-9 else 0.0
            return idx + np.clip(d, -0.5, 0.5)
        return float(idx)

    # Strongest rising edge anywhere, strongest falling edge to its right
    li = int(np.argmax(grad))
    ri = li + 2 + int(np.argmin(grad[li + 2:n])) if li + 2 < n else n - 1
    left = c0 + refine(grad, li)
    right = c0 + refine(grad, ri)
    width_px = right - left
    contrast = float(np.median(prof[int(left - c0):int(right - c0)]) - edge) \
        if right > left else 0.0

    # Plausibility: real bead is near the search centre and within a sane
    # width range; empty-bed specks fail the centring check.
    centred = abs(0.5 * (left + right) - center_col) <= 0.5 * halfwidth
    width_mm = width_px / px_per_mm
    # Edge sharpness: a bead edge transitions within ~3 px; a broad LED
    # hotspot or gradient has a low peak-gradient/contrast ratio.
    sharp = float(np.max(np.abs(grad))) > 0.15 * max(contrast, 1.0)
    ok = (width_px > 2.0 and contrast > 8.0 and centred and sharp
          and min_width_mm <= width_mm <= max_width_mm)
    return {
        "ok": bool(ok),
        "width_mm": float(width_mm),
        "left_px": float(left), "right_px": float(right),
        "contrast": contrast,
    }


def profile_from_frames(frames, band_rows, center_col, halfwidth, px_per_mm):
    """Turn a scan (list of (y_abs_mm, gray_frame)) into a width profile.

    Every row inside the band becomes one sample: y_abs = scan_y +
    (row_center - row) / px_per_mm (image +Y is machine -Y for a forward
    looking cam; caller passes frames already oriented so rows increase
    with decreasing machine Y). Returns sorted [(y_mm, width_mm)].
    """
    r0, r1 = band_rows
    samples = []
    offs = []
    for y_abs, gray in frames:
        band = gray[r0:r1, center_col - halfwidth:center_col + halfwidth]
        if band.size == 0:
            continue
        prof = np.median(band.astype(np.float64), axis=0)
        edge = np.median(np.concatenate([prof[:4], prof[-4:]]))
        mid = np.median(prof[len(prof) // 2 - 4:len(prof) // 2 + 4])
        invert = mid < edge
        rows = band.astype(np.float64)
        if invert:
            rows = 255.0 - rows
        # Smooth along rows (y) and columns (x) so per-row edge picks are
        # stable; bulges we hunt are ~2 mm wide, this kills sub-0.1 mm noise.
        rows = cv2.GaussianBlur(rows, (5, 5), 0)
        gx = np.gradient(rows, axis=1)
        n = rows.shape[1]
        li = np.argmax(gx, axis=1)
        ri = np.array([
            (l + 2 + int(np.argmin(gx[i, l + 2:])) if l + 2 < n - 1 else n - 1)
            for i, l in enumerate(li)
        ])
        w = (ri - li).astype(np.float64) / px_per_mm
        row_center = 0.5 * (r0 + r1)
        ys = y_abs + (row_center - np.arange(r0, r1)) / px_per_mm
        mid_col = 0.5 * n
        for idx, (y, ww) in enumerate(zip(ys, w)):
            l, r = int(li[idx]), int(ri[idx])
            if not (0.15 <= ww <= 2.0):
                continue
            if abs(0.5 * (l + r) - mid_col) > halfwidth - 4:
                # Bead must be fully inside the band (was halfwidth/2; the
                # fine column sat 0.8-1.2 mm off center and got strangled).
                continue
            offs.append(0.5 * (l + r) - mid_col)
            row_edge = float(np.median(np.concatenate([rows[idx, :4], rows[idx, -4:]])))
            row_contrast = float(np.median(rows[idx, l:r])) - row_edge if r > l else 0.0
            if row_contrast > 8.0:
                samples.append((float(y), float(ww)))
    samples.sort()
    if offs:
        med_off = float(np.median(offs)) / px_per_mm
        if abs(med_off) > 0.5:
            print(f"[pa_nc] WARNING: bead center {med_off:+.2f} mm off band "
                  f"center — camera mount or scan X may have shifted")
    return samples


def score_line(profile, seg_bounds, steady_margin=0.3):
    """Score one line's width profile. Lower = steadier bead = better PA.

    profile    : sorted [(y_mm, width_mm)]
    seg_bounds : (y_slow_end, y_fast_end) machine-Y of the two speed
                 transitions for this line.
    Score = RMS deviation from the steady-state (fast-segment core) width,
    normalised by that width, evaluated over the whole line.
    """
    if len(profile) < 20:
        return float("inf")
    y = np.array([p[0] for p in profile])
    w = np.array([p[1] for p in profile])
    # moving-average the width profile over ~1 mm: bulges are ~2 mm wide,
    # per-row measurement noise is far smaller
    dy = np.median(np.diff(y)) if len(y) > 2 else 0.02
    k = max(3, int(1.0 / max(dy, 1e-6)) | 1)
    # np.convolve(mode="same") returns max(len(w), k) samples — if the kernel
    # is longer than a sparse line's data the width array silently GROWS past
    # y and the core mask mismatches. Cap k to the data length (odd).
    k = min(k, len(w) - (1 - len(w) % 2))
    if k >= 3:
        w = np.convolve(w, np.ones(k) / k, mode="same")
    t1, t2 = seg_bounds
    core = (y > t1 + (t2 - t1) * steady_margin) & (y < t2 - (t2 - t1) * steady_margin)
    if core.sum() < 10:
        core = np.ones_like(y, dtype=bool)
    steady = float(np.median(w[core]))
    if steady <= 0:
        return float("inf")
    dev = (w - steady) / steady
    return float(np.sqrt(np.mean(dev ** 2)))


def pick_best_pa(scores, pa_values):
    """Pick best PA from per-line scores; parabolic refine between neighbours."""
    scores = np.asarray(scores, dtype=float)
    pa = np.asarray(pa_values, dtype=float)
    finite = np.where(np.isfinite(scores))[0]
    if len(finite) == 0:
        return None, -1
    i = int(finite[np.argmin(scores[finite])])
    if (0 < i < len(scores) - 1
            and np.isfinite(scores[i - 1]) and np.isfinite(scores[i + 1])):
        s0, s1, s2 = scores[i - 1], scores[i], scores[i + 1]
        denom = s0 - 2 * s1 + s2
        if abs(denom) > 1e-12:
            d = 0.5 * (s0 - s2) / denom
            d = float(np.clip(d, -1.0, 1.0))
            step = pa[1] - pa[0]
            return float(pa[i] + d * step), i
    return float(pa[i]), i
