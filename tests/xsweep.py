#!/usr/bin/env python3
"""X-sweep calibration: find line column vs nozzle X on the nozzle cam."""
import os, time, json, urllib.request
import numpy as np, cv2, requests

MR = "http://127.0.0.1"
CAM = "http://127.0.0.1:8081/?action=snapshot"
OUT = os.path.expanduser("~/pacnc/calib")
os.makedirs(OUT, exist_ok=True)

def gcode(s):
    requests.post(MR + "/printer/gcode/script", json={"script": s}, timeout=60)

def snap(name):
    urllib.request.urlretrieve(CAM, os.path.join(OUT, name))

def line_col(img):
    """Bright-stripe column in bed region (rows 400-950), subpixel."""
    h, w = img.shape
    bed = img[400:950, :].astype(np.float32)
    # column mean brightness
    cp = bed.mean(axis=0)
    # smooth
    k = np.ones(15) / 15
    cps = np.convolve(cp, k, mode="same")
    c = int(np.argmax(cps))
    # subpixel parabola
    if 2 < c < w - 3:
        a, b, cc = cps[c - 1], cps[c], cps[c + 1]
        den = (a - 2 * b + cc)
        sub = c + (0.5 * (a - cc) / den if den != 0 else 0)
    else:
        sub = float(c)
    contrast = float(cps[c] - np.median(cps))
    return sub, contrast

gcode("SET_NOZZLE_LEDS_ON\nM220 S100")
time.sleep(0.5)
gcode("G28 X Y")
time.sleep(1)
gcode("G1 X20 Y150 Z3 F6000")
time.sleep(1.5)

results = []
for x in range(6, 35, 2):
    gcode(f"G1 X{x} Y150 F3600")
    time.sleep(1.2)
    snap(f"sx_{x:03d}.jpg")
    img = cv2.imread(os.path.join(OUT, f"sx_{x:03d}.jpg"), cv2.IMREAD_GRAYSCALE)
    col, contrast = line_col(img)
    results.append({"nozzle_x": x, "col": round(col, 1), "contrast": round(contrast, 1)})
    print(results[-1], flush=True)

# fit col = a*(x-20) + b on high-contrast points
pts = [r for r in results if r["contrast"] > 6]
if len(pts) >= 3:
    xs = np.array([p["nozzle_x"] for p in pts])
    cs = np.array([p["col"] for p in pts])
    a, b = np.polyfit(xs, cs, 1)
    print(json.dumps({"px_per_mm_x": round(float(a), 2),
                      "col_at_x20": round(float(b), 1),
                      "n_pts": len(pts)}))
else:
    print(json.dumps({"error": "insufficient contrast points", "n": len(pts)}))
