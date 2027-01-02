"""Y-direction PA test pattern generator.

Upstream draws lines along X (one photo, wide top-down cam). The nozzle cam
has a ~15 mm FOV, so we rotate the pattern: each PA value gets a line along
Y, and the head scans the line with the cam. Speed transitions happen along
Y, which is exactly the axis the scan resolves.

Geometry (v2, left-edge layout): ALL lines share one X (default X20, the left
edge of the bed, out of the way of purge lines) and are stacked end-to-end
along Y from y_start to y_end (default 20 -> 280). One line per PA value,
each with its own slow/fast/slow speed segments. This makes the whole pattern
a single thin column that fits alongside a purge line during PRINT_START,
and the scan is one continuous Y pass at a fixed X.
"""

import math


def pa_values(pa_start, pa_end, pa_step):
    n = int(round((pa_end - pa_start) / pa_step)) + 1
    return [pa_start + i * (pa_end - pa_start) / (n - 1) for i in range(n)]


def line_geometry(p):
    """Return [(x, y0, y1, t1, t2)] per PA line from conf-style dict p."""
    n = len(p["pa_values"])
    y0 = p["y_start"]
    gap = p.get("line_gap", 2.0)
    if p.get("line_length"):
        L = p["line_length"]
    else:
        L = (p["y_end"] - p["y_start"] - gap * max(n - 1, 0)) / n
    x = p["x_start"]
    out = []
    for i in range(n):
        ly0 = y0 + i * (L + gap)
        ly1 = ly0 + L
        out.append((x, ly0, ly1, ly0 + 0.15 * L, ly0 + 0.70 * L))
    return out


def generate_pattern(p):
    """p: dict with x_start, y_start, y_end (or line_length), pa list,
    slow_speed, fast_speed, hotend_temp, bed_temp, nozzle_diameter,
    filament_diameter, extrusion_multiplier, tool (optional).
    Returns (gcode, lines) where lines = [(x, y0, y1, t1, t2), ...]."""
    pas = p["pa_values"]
    lines = line_geometry(p)
    nd = p.get("nozzle_diameter", 0.4)
    fd = p.get("filament_diameter", 1.75)
    em = p.get("extrusion_multiplier", 1.0)
    ew = round(nd * 1.2, 2)          # extrusion width
    eh = round(nd * 0.75, 2)         # layer height
    rate = (ew * eh * em) / (math.pi * (fd / 2) ** 2)  # E per mm
    slow = p.get("slow_speed", 10) * 60
    fast = p.get("fast_speed", 100) * 60
    g = []
    g.append("G21\nG90\nM83\nM220 S100\nM221 S100")
    heat_end = home_end = 1
    # Mosquito direct-drive rule of thumb: normal line retract = nozzle diameter
    retract = round(nd, 2)
    # Park retract for the hot inspection wait: Mosquito's melt zone is tiny,
    # so ~3 mm fully relieves pressure. More is a Bowden habit: it hauls the
    # melt column toward the heat break (heat-creep/clog risk) and can
    # cavitate the nozzle. The ooze watchdog verifies this holds.
    park_retract = 3.0
    setup = p.get("setup", True)
    wipe = p.get("wipe_macro", "")
    homed = str(p.get("homed_axes", ""))
    xy_homed = "x" in homed and "y" in homed
    z_homed = "z" in homed
    if setup is True or setup == "full":
        # Mirror the user's PRINT_START, but skip what is already done:
        # home only unhomed axes, and skip QGL when the gantry is already
        # fully homed (PRINT_START always QGLs after homing, so homed
        # implies leveled since boot).
        g.append("SKEW_PROFILE LOAD=my_skew_profile")
        if p.get("bed_mesh"):
            g.append("BED_MESH_CLEAR")
            g.append(f"BED_MESH_PROFILE LOAD={p['bed_mesh']}")
        if p.get("z_offset") is not None:
            g.append(f"SET_GCODE_OFFSET Z={p['z_offset']}")
        g.append(f"M140 S{p['bed_temp']}")
        g.append("M104 S150")
        if not xy_homed:
            g.append("G28 X Y")      # home XY while bed/nozzle heat
        g.append("M109 S150")        # nozzle probe temp (no-op if already hot)
        if not z_homed:
            g.append("G28 Z")
        if wipe:
            g.append(wipe)           # preemptive wipe at 150 while bed finishes
        g.append(f"M190 S{p['bed_temp']}")
        heat_end = len(g)    # through the M190 bed wait: fire-and-forget
        if not (xy_homed and z_homed):
            g.append("QUAD_GANTRY_LEVEL")
            g.append("G28 Z")
        g.append("G0 Z20 F3000")
        g.append(f"M109 S{p['hotend_temp']}")
        if wipe:
            g.append(wipe)
        # Purge line matching PRINT_START (X10->X130 at Y5): primes the
        # nozzle cleanly on the bed without midair drool over the brush.
        # Density scales with nozzle: 16 mm E at 0.4 mm -> E = 40 x nd.
        g.append("G1 X10 Y5 F9000")
        g.append(f"G1 Z{eh:.2f} F1000")
        g.append(f"G1 X130 E{40 * nd:.1f} F1200")
        g.append(f"G1 E-{retract:.2f} F1800")
        g.append("G1 Z5 F1200")
        retracted = True
        home_end = len(g)
    elif setup == "reheat":
        # Subsequent pass (retry or fine sweep): already homed, QGL'd, meshed,
        # and bed-hot. Reheat (near-instant: nozzle is kept hot through the
        # inspection sweep), restore the FULL parked filament (the 3 mm
        # anti-ooze park retract + the last line's retract), wipe, and prime.
        g.append("G0 Z20 F3000")
        g.append(f"M109 S{p['hotend_temp']}")
        heat_end = len(g)    # through the M109 reheat wait: fire-and-forget
        g.append(f"G1 E{park_retract + retract:.2f} F1200")
        if wipe:
            g.append(wipe)
        px = lines[0][0]
        g.append(f"G1 X{px:.2f} Y6.00 F9000")
        g.append(f"G1 Z{eh:.2f} F1000")
        g.append(f"G1 Y17.00 E{11.0 * rate * 2.5:.4f} F1200")
        g.append(f"G1 E-{retract:.2f} F1800")
        g.append("G1 Z5 F1200")
        retracted = True
        home_end = len(g)
    else:
        # INLINE mode: called from PRINT_START after purge — already hot,
        # homed, QGL'd, wiped and meshed; do not touch temps or home again.
        g.append("G1 Z5 F1200")
        retracted = False
    for i, pa in enumerate(pas):
        x, y0, y1, t1, t2 = lines[i]
        # hop, move to line start, drop, deretract to match prior retract.
        g.append(f"G1 Z{eh + 0.3:.2f} F1000\nG1 X{x:.2f} Y{y0:.2f} F6000\n"
                 f"G1 Z{eh:.2f} F1000")
        if retracted:
            g.append(f"G1 E{retract:.2f} F1800")
        g.append(f"SET_PRESSURE_ADVANCE ADVANCE={pa:.6f}")
        g.append(f"G1 F{slow}\nG1 Y{t1:.2f} E{(t1 - y0) * rate:.4f}")
        g.append(f"G1 F{fast}\nG1 Y{t2:.2f} E{(t2 - t1) * rate:.4f}")
        g.append(f"G1 F{slow}\nG1 Y{y1:.2f} E{(y1 - t2) * rate:.4f}")
        g.append(f"G1 E-{retract:.2f} F1800")
        retracted = True
    g.append("G1 Z10 F1200\nM107")
    if setup is True or setup in ("full", "reheat"):
        # Big anti-ooze retract, then COOL to ~80% of print temp for the
        # camera window (user spec): viscosity climbs steeply just below
        # print temp, so the hydrostatic weep nearly stops, yet the melt
        # stays well above min_extrude_temp — unlike the old 150 C hold,
        # which partly froze the melt and starved the fine pass. The fine
        # pass starts with M109 S{print_temp} and simply waits out the
        # ~60 s reheat. NO WIPE here: a drool bead reforms within ~3 s of
        # any wipe, so wipes live script-side in pre_scan (check between).
        g.append(f"G1 E-{park_retract:.2f} F600")
        cool = int(round(p["hotend_temp"] * float(p.get("cool_frac", 0.8))))
        g.append(f"M104 S{cool}")
    elif wipe:
        g.append(wipe)
    # Completion flag: direct gcode never changes print_stats state, so the
    # script cannot poll "idle" — it polls THIS. Replaces the fixed-time
    # watermark that made the scan wait out a cold-start estimate even when
    # the machine finished early (warm start: minutes of dead time).
    g.append("SET_GCODE_VARIABLE MACRO=_pa_nc_flag VARIABLE=done VALUE=1")
    # Split points: [0:heat_end] is heating (fire-and-forget, can take many
    # minutes), [heat_end:home_end] is home/mesh/wipe/purge (blocking, <60 s),
    # [home_end:] is the print lines (fire-and-forget + wait_idle). No single
    # HTTP request outlives the 60 s nginx proxy_read_timeout.
    # Returns (gcode, lines, heat_end, home_end).
    return "\n".join(g), lines, heat_end, home_end
