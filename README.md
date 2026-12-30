# pa_nc — Pressure Advance, Nozzle-Cam

Fork of [undingen/PressureAdvanceCamera](https://github.com/undingen/PressureAdvanceCamera)
reworked for an **angled nozzle camera** (3DO Nozzle Camera class) instead of a
top-down endoscope. No cloud (fal.ai) dependency — pure local OpenCV.

## The trick
Upstream prints PA test lines along X and photographs the whole pattern from
above. A nozzle cam can't do that: ~15 mm FOV, angled view. So we rotate the
pattern: each PA value gets a line **along Y** with slow→fast→slow speed
transitions along Y. All nine lines share one X and stack end-to-end
(Y20→Y280), so the whole set is read in **one continuous Y sweep** at 15 mm/s
while frames are mapped to machine Y through Moonraker's live motion
trajectory — no stop-start, no homography, no distortion correction: the line
passes through a fixed row band of the image at constant scale and focus.
The line whose width profile is steadiest across the speed transitions wins;
the best PA is parabolically interpolated between neighbouring lines.

## Two-stage calibration
Coarse pass (PA 0.000–0.120) → scan → fine pass (±0.015 around the coarse
winner) → scan → apply. Runs re-index X by 5 mm on retry so the nozzle never
plows through existing beads.

## LED-edge latency trigger
Camera pipeline latency is measured, not guessed: nozzle LEDs are off during
the approach move and switched on in the same gcode block that starts the
sweep. The brightness jump in the frame stream minus the motion-start time is
the true pipeline latency (measured 30–41 ms on this rig; it wanders run to
run). A bead-span auto-align stays in as a safety net; if the LED edge is
unusable the conf fallback is used and the run says so.

## Install
On the machine running Klipper (the printer Pi):
```bash
curl -fsSL https://raw.githubusercontent.com/hazza64/PressureAdvanceCamera/pa-nc/install.sh | bash
```
The installer clones to `~/pacnc`, builds a venv, writes `conf/pa_nc.conf`,
installs the `PA_NC` macro (auto-detects klipper-config-helper vs stock
Moonraker `shell_command`), sets up the `pa-overlay` systemd service
(self-healing measurement overlay on `:8082`), and symlinks a `pa_nc` CLI.

Options via env or flags: `--dir`, `--config-dir`, `--moonraker-url`,
`--camera-url`, `--no-overlay`. Example:
```bash
PA_NC_CAMERA=http://127.0.0.1:8081/?action=snapshot bash install.sh
```
Remove everything with `uninstall.sh` (add `--purge` to delete the directory).
After install: restart Klipper, then do the one-time camera calibration below.

## Files
- `pa_nc/analyzer.py` — fixed-row-band bead-width measurement + scoring
- `pa_nc/pattern.py` — Y-direction slow-fast-slow stacked-column pattern generator
- `pa_nc/moonraker.py` — minimal Moonraker HTTP client (eventtime watermarks,
  fire-and-forget gcode blocks so long patterns survive proxy timeouts)
- `pa_nc_calibrate.py` — orchestrator (print → scan → analyse → apply)
- `overlay_stream.py` — self-healing MJPEG overlay with live scan annotation
- `install.sh` / `uninstall.sh` — crowsnest-style installer (venv, macro, service)
- `conf/pa_nc.conf.example` — config template; MEASURE-marked values are one-time setup
- `macros/pa_nc.cfg` — Klipper `PA_NC` macro (stock Moonraker `shell_command`)
- `macros/pa_nc_ch.cfg` — same macro for klipper-config-helper (`SHELL_SCRIPT`)
- `tests/synth_test.py` — synthetic end-to-end validation
- `tests/live_test.py` — offline validation of the --live correlation path

## Experimental: live (during-print) measurement

`pa_nc_calibrate.py --live` (or `live_measure: True` in `[scan]`) additionally
records the bead at the deposition point *while the lines print*: band crops
plus nozzle Y from motion_report, measured with the same row-band analyzer.
After the normal sweep, the live trace is cross-correlated against the sweep
profile to recover the window-to-nozzle offset, then per-line scores and the
winning PA are printed side by side.

Why it is opt-in: the camera is fixed-focus, and the sweep band lands on the
focal plane only because the raised scan Z happens to put it there. Whether
the melt pool at extrusion height sits on that arc is unverified — plus the
live view measures the pressurized melt pool, not the relaxed bead, and
toolhead vibration at print accelerations is unquantified. The correlation
table answers all three: if the live trace reproduces the sweep ranking, the
sweep pass becomes optional and the same reader can eventually watch ordinary
prints. Offline validation: `tests/live_test.py`.

## Validation status
- [x] Synthetic end-to-end: recovers PA 0.0472 vs true 0.045
- [x] --live correlation path offline: shift recovered exactly, ranking matches sweep
- [x] Live camera calibration on 3DO nozzle cam (1920×1080, band rows 620–680,
      px_per_mm 62.4, search center col 989)
- [x] Live two-stage runs on Voron 2.4 / StealthBurner, PRILINE white ASA,
      250/65 on textured PEI: converged PA 0.035 (fine valley 0.034–0.037);
      an independent earlier run agreed within ±0.004
- [x] Re-scan repeatability: coarse column re-scored within 1% of original
- [x] LED-edge latency trigger: 30–41 ms measured, auto-align residual ±0.4 mm

## One-time camera calibration
1. `offset_x/y`: jog nozzle tip onto a marker dot, note position; jog until the
   dot sits at `search_center_x` in the image; delta = camera offset.
2. `inspect_z`: Z where the bed is sharp in the band rows (focus distance).
3. `measure_row_top/bottom`: snapshot a printed line, pick a sharp 40-60 px band
   the line sweeps through.
4. `px_per_mm`: photograph two pattern lines (4 mm spacing), measure centre
   distance in px, divide.

## Usage
```
PA_NC              # print pattern, scan, apply best PA
PA_NC RESCAN=1     # pattern already on bed: rescan + apply
PA_NC APPLY=0      # analyse only
PA_NC X=20         # shift pattern +20 mm from conf x_start (fresh beads)
```
Per-tool note for toolchangers (StealthChanger/KTC-Easy): run once per
tool/material and store the result in the per-tool `SET_PRESSURE_ADVANCE`
line rather than globally.

## Requirements
Klipper + Moonraker, any camera exposing an MJPEG stream (`stream_url`) and a
snapshot endpoint, a nozzle LED toggle gcode (`SET_NOZZLE_LEDS_ON/OFF` on
BTT boards), and Python 3.10+ with numpy, opencv-python-headless, requests.

## License
GPL-3.0, same terms as upstream (undingen/PressureAdvanceCamera).
