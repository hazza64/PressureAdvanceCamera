# pa_nc — Pressure Advance, Nozzle-Cam

Fork of [undingen/PressureAdvanceCamera](https://github.com/undingen/PressureAdvanceCamera)
reworked for an **angled nozzle camera** (3DO Nozzle Camera class) instead of a
top-down endoscope. No cloud (fal.ai) dependency — pure local OpenCV.

Where upstream prints the pattern and photographs it once from above, pa_nc
prints, sweeps, measures ~2,500 width samples per line, fights ooze
automatically, and behaves like a polite citizen of a shared printer: it only
homes what's unhomed, skips QGL when already leveled, and never plows the
nozzle through yesterday's beads.

## The trick
A nozzle cam has a ~15 mm FOV at an angle, so the pattern is rotated: each PA
value gets a line **along Y** with slow→fast→slow speed transitions along Y.
All nine lines share one X and stack end-to-end (Y20→Y280), so the whole set
is read in **one continuous Y sweep** at 15 mm/s while frames are mapped to
machine Y through Moonraker's live motion trajectory — no stop-start, no
homography, no distortion correction: the line passes through a fixed row band
of the image at constant scale and focus. Within a line PA is constant, so
width *variation* across the speed transitions is the signal: the steadiest
line wins, and the best PA is interpolated between neighbouring lines.

What the camera sees mid-sweep — a black ASA-CF bead (dark-on-light
auto-polarity) crossing the fixed measurement band on a Garolite sheet,
nozzle top-of-frame, earlier lines of the column at left:

![Sweep frame: bead crossing the measurement band](res/scan_frame.jpg)

## Two-stage calibration
Coarse pass (PA 0.000–0.120) → scan → fine pass (`fine_span`, default ±0.015,
around the coarse winner) → scan → apply. Each run takes an X offset (`X=`) so
every attempt prints on fresh steel; coarse and fine sit 5 mm apart by design.

## Ooze control (the unglamorous 80 %)
A hot nozzle is a leaky valve: retraction is a pressure release, not a
shutoff. The sequence after the last printed line:

1. large relative park retract (3 mm, in M83 — the absolute-mode restore is
   deliberately queued *after* it)
2. cool to ~80 % of print temp (`cool_frac`): viscosity climbs steeply, the
   hydrostatic weep nearly stops, and unlike the old 150 °C hold the melt
   stays above `min_extrude_temp`, so the fine pass never starves
3. wipe → **ooze watchdog** → wipe → sweep. The watchdog does frame
   differencing at scan Z (the camera is rigid on the head, so bed, tip and
   LEDs cancel and only *new* material survives) and reports fresh drool in
   px against a threshold. The second wipe lands seconds before the sweep.

The fine pass begins with `M109 S<print_temp>` and simply waits out the ~60 s
reheat. Bead detection is **auto-polarity**: dark filament on a light plate
(black CF-ASA on Garolite) and light on dark (white ASA on PEI) both work
without configuration.

## Printer etiquette
The preamble mirrors a sane `PRINT_START`: `PLATE=` selects the bed-mesh
profile and that plate's Z-offset (e.g. a crush-compensated flex plate vs a
rigid Garolite sheet), axes are homed only if unhomed, QGL is skipped when
already applied, and the nozzle is wiped at probe temp and again at print
temp. `INLINE=1` skips all setup and prints from an existing hot, homed,
wiped state — for calling from slicer start gcode.

## LED-edge latency trigger
Camera pipeline latency is measured, not guessed: nozzle LEDs are off during
the approach move and switched on in the same gcode block that starts the
sweep. The brightness jump in the frame stream minus the motion-start time is
the true pipeline latency (measured 30–440 ms on this rig; it wanders run to
run). A bead-span auto-align corrects residual frame→Y shift (±0.4 mm
typical); if the LED edge is unusable the conf fallback is used and the run
says so.

## Install
On the machine running Klipper (the printer Pi):
```bash
curl -fsSL https://raw.githubusercontent.com/hazza64/PressureAdvanceCamera/pa-nc/install.sh | bash
```
The installer clones to `~/pacnc`, builds a venv, writes `conf/pa_nc.conf`,
installs the `PA_NC` macro, sets up the `pa-overlay` systemd service
(self-healing measurement overlay on `:8082`), and symlinks a `pa_nc` CLI.

Options via env or flags: `--dir`, `--config-dir`, `--moonraker-url`,
`--camera-url`, `--no-overlay`. Example:
```bash
PA_NC_CAMERA=http://127.0.0.1:8081/?action=snapshot bash install.sh
```
Remove everything with `uninstall.sh` (add `--purge` to delete the directory).
After install: restart Klipper, then do the one-time camera calibration below.

## Usage
From the console (Mainsail/Fluidd):
```
PA_NC                    # full two-stage run, applies best PA when done
PA_NC APPLY=0            # measure only, don't touch PA
PA_NC RESCAN=1           # pattern already on the bed: rescan + analyse
PA_NC X=40               # shift pattern +40 mm from conf x_start (fresh steel)
PA_NC PLATE=garolite     # bed-mesh profile + Z-offset for that plate
PA_NC HOTEND=250 BED=100 # temps (defaults come from conf)
PA_NC INLINE=1           # skip setup; run from PRINT_START context, hot+hom
```
The macro returns immediately (the run is nohup-backgrounded — a blocking
shell command would deadlock the gcode queue the script itself feeds).
Progress: `tail -f ~/printer_data/logs/pa_nc.log`. Direct CLI:
```bash
~/pacnc/run.sh --no-apply --x-offset 40 --hotend-temp 250 --bed-temp 100 \
    --bed-mesh garolite --z-offset 0
```
Per-filament PA on toolchangers (StealthChanger/KTC-Easy): run once per
tool/material and store the result in the per-tool `SET_PRESSURE_ADVANCE`
line — or in the slicer's filament profile start gcode so it travels with the
material (Orca-family: `SET_PRESSURE_ADVANCE ADVANCE=[pressure_advance]`).

## Files
- `pa_nc/analyzer.py` — fixed-row-band bead-width measurement, noise gating, scoring
- `pa_nc/pattern.py` — Y-direction slow-fast-slow stacked-column generator
  (balanced retract/deretract per line, park retract, inspection cool-down)
- `pa_nc/moonraker_client.py` — minimal Moonraker HTTP client (eventtime
  watermarks, fire-and-forget gcode blocks so long patterns survive proxy
  timeouts)
- `pa_nc_calibrate.py` — orchestrator (print → cool → wipe/check/wipe → scan
  → analyse → apply)
- `overlay_stream.py` — self-healing MJPEG overlay with live scan annotation
- `install.sh` / `uninstall.sh` — crowsnest-style installer (venv, macro, service)
- `conf/pa_nc.conf.example` — config template; MEASURE-marked values are one-time setup
- `macros/pa_nc.cfg` — Klipper macro via `gcode_shell_command` (`RUN_SHELL_COMMAND`)
- `macros/pa_nc_ch.cfg` — klipper-config-helper variant (no `PLATE=` yet)
- `tests/synth_test.py` — synthetic end-to-end validation

## One-time camera calibration
1. `offset_x/y`: jog nozzle tip onto a marker dot, note position; jog until the
   dot sits at `search_center_x` in the image; delta = camera offset.
2. `inspect_z`: Z where the bed is sharp in the band rows (focus distance).
3. `measure_row_top/bottom`: snapshot a printed line, pick a sharp 40-60 px band
   the line sweeps through.
4. `px_per_mm`: photograph two pattern lines (4 mm spacing), measure centre
   distance in px, divide.

## Validation status
- [x] Synthetic end-to-end: recovers PA 0.0472 vs true 0.045
- [x] Live camera calibration on 3DO nozzle cam (1920×1080, band rows 620–680,
      px_per_mm 62.4, search center col 989)
- [x] Live two-stage runs, Voron 2.4 / StealthChanger + Mosquito Magnum,
      white ASA on textured PEI: converged PA 0.035, independent run agreed
      within ±0.004
- [x] Auto-polarity: black ASA-CF on tan Garolite (dark-on-light), ~2,500
      samples/line, five-run consensus PA 0.030–0.034 across 250–265 °C
- [x] Ooze regime: fresh-drool reading fell from 276 px (hot hold) to 155 px
      peak (80 % cool + double wipe); fine-pass sample counts recovered
- [x] Re-scan repeatability: coarse column re-scored within 1% of original
- [x] LED-edge latency trigger: 30–440 ms measured range, auto-align residual ±0.4 mm

## Requirements
Klipper + Moonraker, any camera exposing an MJPEG stream (`stream_url`) and a
snapshot endpoint, a nozzle LED toggle gcode (`SET_NOZZLE_LEDS_ON/OFF` on BTT
boards), and Python 3.10+ with numpy, opencv-python-headless, requests.
A wipe target (dock or bed corner) via `wipe_macro` is strongly recommended;
without it the ooze-control wipes are skipped and the sweep relies on the
cool-down alone.

## License
GPL-3.0, same terms as upstream (undingen/PressureAdvanceCamera).
