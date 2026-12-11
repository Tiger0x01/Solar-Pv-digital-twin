"""
make_demo_log.py - produce a demo log that looks like the ESP32's CSV output.

It reproduces the Wokwi panel emulator in Python: irradiance and temperature
follow a clear-sky day, the load knob sweeps the operating point, and a dust
event (soiling) plus a short shading event are injected.  The twin's nominal
parameters are used for the expected power, exactly like the firmware.

Usage:  python3 make_demo_log.py > sample_log.csv
"""
import csv
import math
import random
import sys

import pv_twin as tw

random.seed(7)
DT = 30.0                # seconds between samples (firmware publishes every 2 s)
MINUTES = 24 * 60        # one simulated day
LOAD_R_MIN, LOAD_R_MAX = 0.5, 400.0
START_HOUR = 6.0

rows = []
energy_meas = energy_ideal = 0.0
t_s = 0.0
minutes = 0.0
while minutes < MINUTES:
    hour = (START_HOUR + minutes / 60.0) % 24.0

    # --- clear-sky irradiance: bell curve, sunrise 6:00, sunset 18:00
    if 6.0 <= hour <= 18.0:
        g = 880.0 * math.sin(math.pi * (hour - 6.0) / 12.0) ** 1.15
    else:
        g = 0.0
    g = max(0.0, g + random.gauss(0, 4.0))

    # --- panel back temperature: ambient + irradiance heating
    ambient = 27.0 + 4.0 * math.sin(math.pi * (hour - 6.0) / 14.0)
    tc = ambient + 0.030 * g + random.gauss(0, 0.15)

    # --- soiling: clean in the morning, dust builds 10:00-13:00, cleaned at 15:00
    if hour < 10.0:
        dust = 0.0
    elif hour < 13.0:
        dust = 0.55 * (hour - 10.0) / 3.0
    elif hour < 15.0:
        dust = 0.55
    else:
        dust = max(0.0, 0.55 * (1.0 - (hour - 15.0) / 0.5))

    # --- short shading event 12:10-12:25
    shaded = 12 + 10 / 60.0 <= hour < 12 + 25 / 60.0

    # --- load: the electronic load sits near the MPP most of the day, and sweeps
    #     the whole curve twice (08:00 and 16:00) so the I-V trace gets logged.
    mpp_now = tw.mpp_fast(tw.TRUE_PANEL, g, tc) if g > 50 else {"vmp": 0, "imp": 0}
    if mpp_now["imp"] > 0.02:
        r_mpp = mpp_now["vmp"] / mpp_now["imp"]
    else:
        r_mpp = 20.0
    sweeping = (7.9 <= hour <= 8.2) or (15.9 <= hour <= 16.2)
    if sweeping:
        u = (hour % 0.3) / 0.3
        r_load = LOAD_R_MIN * (LOAD_R_MAX / LOAD_R_MIN) ** u
    else:
        r_load = r_mpp * (1.0 + 0.06 * math.sin(2 * math.pi * minutes / 90.0))

    g_panel = g * (1.0 - 0.85 * dust) * (0.45 if shaded else 1.0)
    op = tw.operating_point(tw.TRUE_PANEL, g_panel, tc, r_load)
    v = op["v"] * (1 + random.gauss(0, 0.002))
    i = op["i"] * (1 + random.gauss(0, 0.003))
    p = v * i

    p_exp = tw.power_at_v(tw.NOMINAL, g, tc, v)          # same-voltage prediction
    p_mpp = tw.mpp_fast(tw.NOMINAL, g, tc)["pmp"]             # ideal MPP of a clean panel
    dev = (p_exp - p) / p_exp if p_exp > 0.5 else 0.0

    energy_meas += p * DT / 3600.0
    energy_ideal += p_mpp * DT / 3600.0
    pr = energy_meas / energy_ideal if energy_ideal > 0.001 else 0.0
    fault = 1 if dev > 0.15 and p_exp > 0.5 else 0

    rows.append([int(t_s * 1000), round(v, 2), round(i, 3), round(p, 2), round(g, 0),
                 round(tc, 1), round(p_exp, 2), round(p_mpp, 2), round(dev * 100, 1),
                 round(pr, 3), fault, round(dust, 2), int(shaded)])

    t_s += DT
    minutes += DT / 60.0

w = csv.writer(sys.stdout)
w.writerow(["ts_ms", "v", "i", "p", "g", "t", "p_exp", "p_mpp", "dev_pct", "pr",
            "fault", "dust", "shade"])
w.writerows(rows)
print(f"# {len(rows)} rows written", file=sys.stderr)
