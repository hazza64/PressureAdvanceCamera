"""Minimal Moonraker HTTP client + snapshot capture."""

import time

import requests


class Moonraker:
    def __init__(self, base_url="http://localhost:7126"):
        self.base = base_url.rstrip("/")
        self.s = requests.Session()

    def _retry(self, fn, tries=6, delay=2.0):
        """Run fn(), retrying transient Moonraker/Klipper unavailability
        (Klippy restart window, 503, connection refused). A 400 means the
        command itself was rejected — retrying that only wastes time."""
        last = None
        for i in range(tries):
            try:
                return fn()
            except Exception as exc:
                if "400" in str(exc):
                    raise
                last = exc
                time.sleep(delay)
        raise last

    def gcode(self, script, timeout=1800, wait_complete=True, expect_s=0.0):
        """Send gcode. With wait_complete=False the commands are queued and we
        return immediately (avoids the 60 s nginx proxy_read_timeout), along
        with an eventtime watermark = now + expect_s + 5 s margin. Pass that
        watermark to wait_idle() to know when the queue has really drained
        (this Moonraker lacks toolhead.motion_pending).
        """
        if not wait_complete:
            wm = self.query_eventtime() + expect_s + 5.0

            def post():
                r = self.s.post(f"{self.base}/printer/gcode/script",
                                json={"script": script, "hold_on_error": True},
                                timeout=timeout)
                r.raise_for_status()
            self._retry(post)
            return wm

        def post2():
            r = self.s.post(f"{self.base}/printer/gcode/script",
                            json={"script": script}, timeout=timeout)
            r.raise_for_status()
        self._retry(post2)
        return None

    def query_eventtime(self):
        def get():
            r = self.s.get(f"{self.base}/printer/objects/query",
                           params={"toolhead": ""}, timeout=5)
            r.raise_for_status()
            j = r.json()
            if "result" not in j:
                raise RuntimeError(
                    f"moonraker: {j.get('error', {}).get('message', str(j)[:120])}")
            return j["result"]["eventtime"]
        return self._retry(get)

    def wait_idle(self, watermark=None, timeout=900, poll=1.0):
        """Idle = no print job AND (if given) wall-clock eventtime has passed the
        watermark captured before a fire-and-forget gcode submission.
        NOTE: toolhead.eventtime is ONLY present when toolhead is queried alone;
        in a combined query Moonraker returns eventtime: null. estimated_print_time
        is useless here because it STALLS during M109/M190/TEMPERATURE_WAIT."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            st = self.query(["print_stats"])
            if st["print_stats"]["state"] in ("ready", "complete", "standby"):
                if watermark is None:
                    return
                if self.query_eventtime() >= watermark:
                    return
            time.sleep(poll)
        raise TimeoutError("printer did not become idle")

    def query(self, sections):
        def get():
            r = self.s.get(f"{self.base}/printer/objects/query",
                           params={s: "" for s in sections}, timeout=10)
            r.raise_for_status()
            j = r.json()
            if "result" not in j:
                raise RuntimeError(
                    f"moonraker: {j.get('error', {}).get('message', str(j)[:120])}")
            return j["result"]["status"]
        return self._retry(get)

    def set_pa_flag(self, value):
        """Reset/set the pattern completion flag (needs _pa_nc_flag macro)."""
        try:
            self.gcode("SET_GCODE_VARIABLE MACRO=_pa_nc_flag "
                       f"VARIABLE=done VALUE={int(value)}")
            return True
        except Exception:
            return False

    def wait_pa_flag(self, timeout=900, poll=1.0):
        """True when the pattern's trailing SET_GCODE_VARIABLE fired.
        Returns False (caller falls back to the time watermark) if the flag
        macro is not installed or the query shape changed."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                st = self.query(["gcode_macro _pa_nc_flag"])
            except Exception:
                return False
            if st.get("gcode_macro _pa_nc_flag", {}).get("done"):
                return True
            time.sleep(poll)
        return False

    def ensure_homed(self):
        """Home XY+Z if a restart/abort cleared kinematics (G1 needs it)."""
        axes = self.query(["toolhead"])["toolhead"].get("homed_axes", "")
        if not all(a in axes for a in "xyz"):
            self.gcode("G28\nM400")

    def move(self, x=None, y=None, z=None, speed=150):
        parts = [f"{a}{v}" for a, v in (("X", x), ("Y", y), ("Z", z)) if v is not None]
        self.gcode("G1 " + " ".join(parts) + f" F{int(speed * 60)}\nM400")


def capture(snapshot_url, retries=3, timeout=8):
    """Grab one JPEG from crowsnest/mainsail snapshot endpoint -> gray frame."""
    import cv2
    import numpy as np
    last = None
    for _ in range(retries):
        try:
            r = requests.get(snapshot_url, timeout=timeout)
            r.raise_for_status()
            img = cv2.imdecode(np.frombuffer(r.content, np.uint8), cv2.IMREAD_GRAYSCALE)
            if img is not None:
                return img
        except Exception as e:
            last = e
        time.sleep(1)
    raise RuntimeError(f"snapshot failed: {last}")
