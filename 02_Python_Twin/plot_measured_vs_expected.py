"""
plot_measured_vs_expected.py - turn a logged CSV into the demo-results figures.

Input CSV: the file the ESP32 prints to the serial monitor (DATA,... lines) or the
CSV produced by make_demo_log.py / the dashboard logger.  Expected columns:
ts_ms, v, i, p, g, t  and optionally p_exp, p_mpp, dev_pct, pr, fault.

Usage:
    python3 plot_measured_vs_expected.py sample_log.csv
Writes  figures/fig1_power_vs_time.png, fig2_measured_vs_expected.png,
        figures/fig3_iv_curves.png, fig4_performance_ratio.png
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import pv_twin as tw

ALARM = 0.15


def load(path):
    df = pd.read_csv(path, comment="#")
    if "ts_ms" in df:
        df["minutes"] = df["ts_ms"] / 60000.0
    else:
        df["minutes"] = np.arange(len(df)) * 2.0 / 60.0
    # recompute the twin output if the log only has raw measurements
    if "p_exp" not in df:
        df["p_exp"] = [tw.power_at_v(tw.NOMINAL, g, t, v)
                       for g, t, v in zip(df["g"], df["t"], df["v"])]
    if "p_mpp" not in df:
        df["p_mpp"] = [tw.mpp_fast(tw.NOMINAL, g, t)["pmp"] for g, t in zip(df["g"], df["t"])]
    df["dev_pct"] = (df["p_exp"] - df["p"]) / df["p_exp"].where(df["p_exp"] > 0.5) * 100
    return df


def main(path):
    df = load(path)
    os.makedirs("figures", exist_ok=True)

    # fig 1 - measured vs expected power over the day
    fig, ax = plt.subplots(figsize=(9, 4.2))
    ax.plot(df["minutes"], df["p_mpp"], "--", color="#888", lw=1.2,
            label="expected at MPP (clean panel)")
    ax.plot(df["minutes"], df["p_exp"], color="#0a7", lw=1.6,
            label="expected at measured voltage")
    ax.plot(df["minutes"], df["p"], color="#c33", lw=1.4, label="measured")
    if "fault" in df:
        f = df["fault"].astype(bool)
        ax.fill_between(df["minutes"], 0, df["p_mpp"].max() * 1.05, where=f,
                        color="#f2c", alpha=0.12, label="alarm (>15 %)")
    ax.set_xlabel("time [min]")
    ax.set_ylabel("power [W]")
    ax.set_title("Measured vs modelled PV power")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("figures/fig1_power_vs_time.png", dpi=150)

    # fig 2 - scatter with the 15 % band
    fig, ax = plt.subplots(figsize=(9, 4.2))
    ax.scatter(df["p_exp"], df["p"], s=4, alpha=0.4, color="#c33")
    lim = max(df["p_exp"].max(), df["p"].max()) * 1.05
    ax.plot([0, lim], [0, lim], color="#333", lw=1, label="perfect twin")
    ax.plot([0, lim], [0, lim * (1 - ALARM)], "--", color="#e67e22", lw=1,
            label=f"-{ALARM:.0%} alarm limit")
    ax.set_xlabel("expected power [W]")
    ax.set_ylabel("measured power [W]")
    ax.set_title("Deviation check")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("figures/fig2_measured_vs_expected.png", dpi=150)

    # fig 3 - I-V curves at three irradiance levels
    fig, ax = plt.subplots(figsize=(9, 4.2))
    for g, c in ((300, "#1f77b4"), (600, "#2ca02c"), (900, "#d62728")):
        v, i = tw.iv_curve(tw.NOMINAL, g, 45.0, 120)
        m = tw.mpp(tw.NOMINAL, g, 45.0)
        ax.plot(v, i, color=c, label=f"G={g} W/m2")
        ax.plot([m["vmp"]], [m["imp"]], "o", color=c)
        ax.annotate(f"{m['pmp']:.1f} W", (m["vmp"], m["imp"]),
                    textcoords="offset points", xytext=(6, 4), fontsize=8, color=c)
    ax.set_xlabel("voltage [V]")
    ax.set_ylabel("current [A]")
    ax.set_title("I-V curve of the twin at 45 degC (dots = MPP)")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("figures/fig3_iv_curves.png", dpi=150)

    # fig 4 - performance ratio
    fig, ax = plt.subplots(figsize=(9, 3.4))
    ax.plot(df["minutes"], df["pr"] * 100, color="#345", lw=1.5)
    ax.set_xlabel("time [min]")
    ax.set_ylabel("PR [%]")
    ax.set_title("Performance ratio (MPP-referenced, cumulative)")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("figures/fig4_performance_ratio.png", dpi=150)

    print("rows:", len(df),
          "| mean dev %:", round(df["dev_pct"].mean(), 2),
          "| max dev %:", round(df["dev_pct"].max(), 1),
          "| alarm samples:", int(df.get("fault", pd.Series([0])).sum()),
          "| final PR:", round(float(df["pr"].iloc[-1]), 3))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "sample_log.csv")
