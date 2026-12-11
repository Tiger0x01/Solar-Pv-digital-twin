"""
pv_twin.py - single-diode PV model / digital-twin engine (Python side).

Same equations as the ESP32 firmware (01_Wokwi_Project/pv_model.h), so the twin
here and the twin on the board agree.  The maximum-power point is computed twice:
with our own bisection solver and with pvlib (if installed), and the two are
compared in `selftest()`.

Equations (single diode, series + shunt resistance), Tc in degC:

    I = IL - I0*(exp((V + I*Rs)/(n*Ns*Vth)) - 1) - (V + I*Rs)/Rsh
    Vth = k*Tc_K/q
    IL  = (G/Gref) * (Isc_ref + alpha_Isc*(Tc - 25))
    I0  = I0_ref * (Tc_K/Tref_K)**3 * exp(q*Eg/(n*k) * (1/Tref_K - 1/Tc_K))

I0_ref is fixed by requiring the model to reproduce Voc_ref at 1000 W/m2, 25 C.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

Q_E = 1.602176634e-19
K_B = 1.380649e-23
T_REF_K = 298.15
G_REF = 1000.0

try:                      # pvlib is optional: the model works without it
    from pvlib import pvsystem as _pvlib_ps

    HAVE_PVLIB = True
except Exception:         # pragma: no cover
    HAVE_PVLIB = False


@dataclass
class PvParams:
    """Module-level single-diode parameters (36-cell, ~20 W panel)."""
    Ns: float = 36.0
    n: float = 1.30
    Rs: float = 0.35
    Rsh: float = 300.0
    Isc_ref: float = 1.25
    Voc_ref: float = 21.60
    alpha_Isc: float = 0.000625
    Eg: float = 1.121
    name: str = "nominal"


# The twin's belief (nameplate) and the "physical" panel used by the emulator.
NOMINAL = PvParams(name="nominal")
TRUE_PANEL = PvParams(n=1.35, Rs=0.45, Rsh=250.0, Isc_ref=1.28,
                      Voc_ref=21.75, alpha_Isc=0.000640, name="true")


def thermal_voltage(p: PvParams, tc: float) -> float:
    return p.n * p.Ns * K_B * (tc + 273.15) / Q_E


def photo_current(p: PvParams, g: float, tc: float) -> float:
    return max(0.0, (g / G_REF) * (p.Isc_ref + p.alpha_Isc * (tc - 25.0)))


def i0_ref(p: PvParams) -> float:
    a = thermal_voltage(p, 25.0)
    return (p.Isc_ref - p.Voc_ref / p.Rsh) / (np.exp(min(p.Voc_ref / a, 80.0)) - 1.0)


def saturation_current(p: PvParams, tc: float) -> float:
    tk = tc + 273.15
    ex = (Q_E * p.Eg / (p.n * K_B)) * (1.0 / T_REF_K - 1.0 / tk)
    return i0_ref(p) * (tk / T_REF_K) ** 3 * np.exp(min(ex, 80.0))


def current_at_v(p: PvParams, g: float, tc: float, v: float) -> float:
    """Panel current at terminal voltage v (bisection, same as the firmware)."""
    il = photo_current(p, g, tc)
    i0 = saturation_current(p, tc)
    a = thermal_voltage(p, tc)

    def f(i):
        vd = v + i * p.Rs
        return il - i0 * (np.exp(min(vd / a, 80.0)) - 1.0) - vd / p.Rsh - i

    lo, hi = 0.0, il * 1.02 + 1e-4
    if f(lo) <= 0.0:
        return 0.0
    if f(hi) >= 0.0:
        return hi
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if f(mid) > 0.0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def power_at_v(p: PvParams, g: float, tc: float, v: float) -> float:
    return v * current_at_v(p, g, tc, v)


def voc(p: PvParams, g: float, tc: float) -> float:
    lo, hi = 0.0, p.Ns * 0.8 + 1.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if current_at_v(p, g, tc, mid) > 1e-5:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def mpp(p: PvParams, g: float, tc: float, steps: int = 400) -> dict:
    """Maximum power point by sweeping the curve (robust, no Newton)."""
    v = np.linspace(0.0, voc(p, g, tc), steps)
    i = np.array([current_at_v(p, g, tc, x) for x in v])
    pv = v * i
    k = int(np.argmax(pv))
    return {"vmp": float(v[k]), "imp": float(i[k]), "pmp": float(pv[k])}


def mpp_pvlib(p: PvParams, g: float, tc: float) -> dict | None:
    """Same MPP from pvlib's Lambert-W solver, for cross-checking."""
    if not HAVE_PVLIB:
        return None
    out = _pvlib_ps.singlediode(
        photocurrent=photo_current(p, g, tc),
        saturation_current=saturation_current(p, tc),
        resistance_series=p.Rs,
        resistance_shunt=p.Rsh,
        nNsVth=thermal_voltage(p, tc),
        method="lambertw",
    )
    return {"vmp": float(out["v_mp"]), "imp": float(out["i_mp"]), "pmp": float(out["p_mp"])}


def current_at_v_pvlib(p: PvParams, g: float, tc: float, v: float) -> float | None:
    """pvlib's own I(V) solver, used only to cross-check current_at_v."""
    if not HAVE_PVLIB:
        return None
    return float(_pvlib_ps.i_from_v(
        voltage=v,
        photocurrent=photo_current(p, g, tc),
        saturation_current=saturation_current(p, tc),
        resistance_series=p.Rs,
        resistance_shunt=p.Rsh,
        nNsVth=thermal_voltage(p, tc),
        method="lambertw",
    ))


def iv_curve(p: PvParams, g: float, tc: float, n: int = 64) -> tuple[np.ndarray, np.ndarray]:
    v = np.linspace(0.0, voc(p, g, tc), n)
    i = np.array([current_at_v(p, g, tc, x) for x in v])
    return v, i


def current_at_v_vec(p: PvParams, g: float, tc: float, v):
    """Vectorised I(V) by fixed-point iteration - fast, used for curves/MPP."""
    v = np.asarray(v, dtype=float)
    il = photo_current(p, g, tc)
    i0 = saturation_current(p, tc)
    a = thermal_voltage(p, tc)
    i = np.clip(il * 0.9, 1e-6, None) * np.ones_like(v)
    for _ in range(80):
        vd = v + i * p.Rs
        i_new = il - i0 * (np.exp(np.minimum(vd / a, 80.0)) - 1.0) - vd / p.Rsh
        i = np.clip(i_new, 0.0, il * 1.02)
    return i


def mpp_fast(p: PvParams, g: float, tc: float, steps: int = 160) -> dict:
    v = np.linspace(0.0, voc(p, g, tc), steps)
    i = current_at_v_vec(p, g, tc, v)
    pw = v * i
    k = int(np.argmax(pw))
    return {"vmp": float(v[k]), "imp": float(i[k]), "pmp": float(pw[k])}


def iv_curve(p: PvParams, g: float, tc: float, n: int = 64):
    v = np.linspace(0.0, voc(p, g, tc), n)
    return v, current_at_v_vec(p, g, tc, v)


def operating_point(p: PvParams, g: float, tc: float, r_load: float) -> dict:
    """Terminal point of the panel feeding a resistive load r_load."""
    lo, hi = 0.0, voc(p, g, tc)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if current_at_v(p, g, tc, mid) - mid / r_load > 0.0:
            lo = mid
        else:
            hi = mid
    v = 0.5 * (lo + hi)
    return {"v": v, "i": v / r_load, "p": v * v / r_load}


def selftest() -> None:
    """Print STC numbers and the agreement with pvlib."""
    for p in (NOMINAL, TRUE_PANEL):
        own = mpp(p, 1000.0, 25.0)
        ref = mpp_pvlib(p, 1000.0, 25.0)
        print(f"[{p.name:8s}] Isc={current_at_v(p,1000,25,0):.3f} A  "
              f"Voc={voc(p,1000,25):.2f} V  Pmp={own['pmp']:.2f} W "
              f"(Vmp={own['vmp']:.2f} V, Imp={own['imp']:.3f} A)")
        if ref:
            err = abs(own["pmp"] - ref["pmp"]) / ref["pmp"] * 100
            print(f"           pvlib Pmp={ref['pmp']:.2f} W  -> difference {err:.2f} %")
            i_pv = current_at_v_pvlib(p, 1000.0, 25.0, own["vmp"])
            print(f"           pvlib I at our Vmp = {i_pv:.4f} A vs ours {own['imp']:.4f} A")
    print("pvlib available:", HAVE_PVLIB)


if __name__ == "__main__":
    selftest()
