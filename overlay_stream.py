"""Live nozzle-cam overlay: draws the pa_nc measurement band on the stream.

Run on the Pi:  .venv/bin/python overlay_stream.py --conf conf/pa_nc.conf
Then open      http://<pi>:8082  in a browser during a scan.
"""
import argparse
import configparser
import os
import threading
import time

import cv2
import numpy as np
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ap = argparse.ArgumentParser()
ap.add_argument("--conf", required=True)
ap.add_argument("--port", type=int, default=8082)
args = ap.parse_args()


def _read_box(path):
    c = configparser.ConfigParser()
    c.read(path)
    return (
        c.getint("camera", "measure_row_top"),
        c.getint("camera", "measure_row_bottom"),
        c.getint("camera", "search_center_x"),
        c.getint("camera", "search_halfwidth"),
        c.get("camera", "snapshot_url").replace("?action=snapshot", "?action=stream"),
    )


TOP, BOT, CX, HW, URL = _read_box(args.conf)
_conf_mtime = os.path.getmtime(args.conf)
_last_check = time.monotonic()

cap = None
cap_lock = threading.Lock()
_next_open = 0.0


def _get_cap():
    """Lazy, self-healing camera open. If the stream is down (service started
    before crowsnest, camera USB blip), retry every 2 s instead of serving a
    dead stream forever."""
    global cap, _next_open
    with cap_lock:
        if cap is not None:
            return cap
        now = time.monotonic()
        if now < _next_open:
            return None
        _next_open = now + 2.0
        c = cv2.VideoCapture(URL)
        if c.isOpened():
            cap = c
            print("overlay: camera stream (re)opened", flush=True)
            return cap
        c.release()
        return None


def _drop_cap():
    global cap
    with cap_lock:
        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass
            cap = None


def _maybe_reload():
    global TOP, BOT, CX, HW, _conf_mtime, _last_check
    now = time.monotonic()
    if now - _last_check < 2.0:
        return
    _last_check = now
    try:
        mt = os.path.getmtime(args.conf)
        if mt != _conf_mtime:
            TOP, BOT, CX, HW, _ = _read_box(args.conf)
            _conf_mtime = mt
            print(f"reloaded overlay: band rows {TOP}-{BOT}, col {CX}+/-{HW}", flush=True)
    except Exception:
        pass


def annotated():
    _maybe_reload()
    c = _get_cap()
    if c is None:
        return None
    with cap_lock:
        ok, frame = c.read()
    if not ok:
        _drop_cap()
        return None
    h, w = frame.shape[:2]
    cv2.rectangle(frame, (CX - HW, TOP), (CX + HW, BOT), (0, 0, 255), 2)
    cv2.line(frame, (0, TOP), (w, TOP), (0, 255, 0), 1)
    cv2.line(frame, (0, BOT), (w, BOT), (0, 255, 0), 1)
    cv2.line(frame, (CX, 0), (CX, h), (255, 0, 0), 1)
    return frame


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type",
                         "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                frame = annotated()
                if frame is None:
                    # camera down / starting: hold the client, don't hang up
                    time.sleep(0.25)
                    continue
                ok, jpg = cv2.imencode(".jpg", frame,
                                        [cv2.IMWRITE_JPEG_QUALITY, 80])
                if not ok:
                    continue
                b = jpg.tobytes()
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                 b"Content-Length: " + str(len(b)).encode() +
                                 b"\r\n\r\n" + b + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *a):
        pass


if __name__ == "__main__":
    print(f"overlay on :{args.port} (band rows {TOP}-{BOT}, col {CX}+/-{HW})")
    ThreadingHTTPServer(("0.0.0.0", args.port), Handler).serve_forever()
