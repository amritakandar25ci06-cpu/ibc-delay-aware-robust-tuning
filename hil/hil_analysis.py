"""
hil_analysis.py - turn the C-HIL CSV captures into the journal's numbers and figures
=====================================================================================
Run after a HIL session (normal Python 3 with numpy, pandas, matplotlib):

    python hil_analysis.py  C:\\HIL\\results            (folder with the CSV files)
    python hil_analysis.py  C:\\HIL\\results  --loopgain loop_gain.csv

Expected CSV names (as written by hil_fullscale_tests.py or saved by hand):
    <set>_startup.csv, <set>_steady_180V.csv, <set>_input_step.csv,
    <set>_steady_250V.csv, <set>_load_step.csv, single_input_step.csv, ...
with <set> one of  proposed, conv, nominal, nodelay, single  (any name works).
Columns: Time plus any of Vout, Vin, IL1, IL2 (Typhoon capture export).

The metrics use the SAME definitions as the Simulink study
(metrics_from_signals.m): 1 % recovery band, 2 % settling band, 2-ms steady
windows, 50-ms event window, mismatch M = |I1-I2| / mean * 100.

Outputs (written to <folder>/analysis):
    hil_metrics.csv            one row per file
    hil_tables.tex             LaTeX rows for the C-HIL tables of Section VI
    fig_hil_<test>.pdf/.png    overlay of all gain sets for each test
    loop_gain_results.csv,
    fig_hil_loopgain.pdf       (only with --loopgain) measured vs predicted

loop_gain.csv format (type the values written down during the session):
    set,loop,f_Hz,dB,deg
    proposed,current,1500,6.1,-121.5
    ...
"""
import argparse
import os
import re
import sys

import numpy as np
import pandas as pd

VREF = 400.0
REC_BAND = 0.01      # recovery band (fraction of Vref)
SET_BAND = 0.02      # settling band (fraction of Vref)
TW = 2e-3            # steady-state window [s]
EV_WIN = 0.05        # event window [s]

# Predicted nominal-plant margins at 180 V with the one-sample delay
# (discrete model, margins.csv); used for the loop-gain comparison.
PREDICTED = {
    ("proposed", "current"): (2630.0, 40.0), ("proposed", "voltage"): (352.0, 35.0),
    ("conv", "current"): (3790.0, 36.0),     ("conv", "voltage"): (550.0, 16.0),
    ("nominal", "current"): (2950.0, 40.0),  ("nominal", "voltage"): (559.0, 44.0),
    ("nodelay", "current"): (3210.0, 43.0),  ("nodelay", "voltage"): (470.0, 53.0),
}
SET_LABEL = {"proposed": "Proposed", "conv": "Conventional", "nominal": "RCO nominal",
             "nodelay": "RCO robust, $n{=}0$", "single": "Proposed, single update",
             "bringup": "Bring-up", "classical": "Classical"}
STYLE = {"classical": (0, (3, 1)), "proposed": "-", "conv": "--", "nominal": "-.", "nodelay": ":", "single": (0, (5, 1, 1, 1))}


# ----------------------------------------------------------------- reading
def read_capture(path):
    df = pd.read_csv(path)
    cols = {c: re.sub(r"\s*\[.*\]\s*$", "", c).strip().lower() for c in df.columns}
    df = df.rename(columns=cols)
    tcol = next((c for c in df.columns if c.startswith("time")), df.columns[0])
    out = {"t": df[tcol].to_numpy(dtype=float)}
    for key in ("vout", "vin", "il1", "il2"):
        if key in df.columns:
            out[key] = df[key].to_numpy(dtype=float)
    out["t"] = out["t"] - out["t"][0]
    return out


def classify(name):
    n = name.lower()
    for key in ("startup", "input_step", "load_step", "steady_180", "steady_250", "steady"):
        if key in n:
            return key
    return "other"


def gain_set(name):
    return os.path.splitext(os.path.basename(name))[0].split("_")[0].lower()


# ----------------------------------------------------------------- metrics
def movavg(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def find_event(d, test):
    t = d["t"]
    dt = np.median(np.diff(t))
    n50 = max(1, int(round(50e-6 / dt)))          # one switching period
    if test == "input_step" and "vin" in d:
        v = d["vin"]
        lo, hi = np.percentile(v, 5), np.percentile(v, 95)
        if hi - lo > 10:
            return t[np.argmax(v > 0.5 * (lo + hi))]
    if test == "load_step" and "il1" in d and "il2" in d:
        itot = movavg(d["il1"] + d["il2"], n50)
        lo, hi = np.percentile(itot, 5), np.percentile(itot, 95)
        if hi - lo > 0.3:
            return t[np.argmax(itot > 0.5 * (lo + hi))]
    if test == "startup":
        v = d["vout"]
        k = np.argmax(v > v[0] + 2.0)
        return t[k] if k > 0 else t[0]
    return None


def steady(v, i1, i2):
    m = {"Vmean": np.mean(v), "Vpp": np.ptp(v)}
    if i1 is not None and i2 is not None:
        a, b = np.mean(i1), np.mean(i2)
        m.update({"I1": a, "I2": b, "I1pp": np.ptp(i1), "I2pp": np.ptp(i2),
                  "M_pct": abs(a - b) / ((a + b) / 2) * 100 if (a + b) > 0 else np.nan})
    return m


def metrics(d, test):
    t, v = d["t"], d["vout"]
    i1, i2 = d.get("il1"), d.get("il2")
    m = {"duration_ms": (t[-1] - t[0]) * 1e3}
    te = find_event(d, test)
    m["t_event_ms"] = np.nan if te is None else te * 1e3
    if test == "startup" and te is not None:
        w = t >= te
        vs, ts = v[w], t[w]
        m["os_pct"] = max(0.0, (vs.max() - VREF) / VREF * 100)
        out = np.where(np.abs(vs - VREF) > SET_BAND * VREF)[0]
        m["ts_ms"] = 0.0 if out.size == 0 else (ts[min(out[-1] + 1, ts.size - 1)] - te) * 1e3
        tail = t >= t[-1] - TW
        m.update({k + "_end": val for k, val in steady(v[tail], None if i1 is None else i1[tail],
                                                          None if i2 is None else i2[tail]).items()})
    elif test in ("input_step", "load_step") and te is not None:
        pre = (t >= te - TW) & (t < te)
        if pre.any():
            m.update({k + "_pre": val for k, val in steady(v[pre], None if i1 is None else i1[pre],
                                                              None if i2 is None else i2[pre]).items()})
        ew = (t >= te) & (t <= te + EV_WIN)
        ve, tw = v[ew], t[ew]
        m["dip_V"] = max(0.0, VREF - ve.min())
        m["peak_V"] = max(0.0, ve.max() - VREF)
        m["dev_pct"] = max(m["dip_V"], m["peak_V"]) / VREF * 100
        out = np.where(np.abs(ve - VREF) > REC_BAND * VREF)[0]
        m["rec_ms"] = 0.0 if out.size == 0 else (tw[out[-1]] - te) * 1e3
        m["rec_censored"] = bool(out.size and tw[out[-1]] >= tw[-1] - 2 * np.median(np.diff(t)))
        post = t >= t[-1] - TW
        m.update({k + "_post": val for k, val in steady(v[post], None if i1 is None else i1[post],
                                                           None if i2 is None else i2[post]).items()})
    else:
        m.update(steady(v, i1, i2))
    return m


# ----------------------------------------------------------------- figures
def ieee_axes(nrows=1, h=2.6):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "serif", "font.size": 8, "axes.linewidth": 0.6,
                         "lines.linewidth": 0.9, "legend.fontsize": 7, "legend.frameon": False})
    fig, ax = plt.subplots(nrows, 1, figsize=(3.5, h), sharex=True)
    return fig, np.atleast_1d(ax)


def plot_test(files, test, outdir):
    sets = [(gain_set(f), read_capture(f)) for f in files]
    has_i = all("il1" in d for _, d in sets)
    fig, ax = ieee_axes(2 if has_i else 1, 3.2 if has_i else 2.0)
    for s, d in sets:
        te = find_event(d, test) or 0.0
        tt = (d["t"] - te) * 1e3
        ls = STYLE.get(s, "-")
        ax[0].plot(tt, d["vout"], linestyle=ls, color="k", label=SET_LABEL.get(s, s))
        if has_i:
            # one-switching-period average, so the 20-kHz ripple does not hide the transient
            n50 = max(1, int(round(50e-6 / np.median(np.diff(d["t"])))))
            ax[1].plot(tt, movavg(d["il1"], n50), linestyle=ls, color="k")
            ax[1].plot(tt, movavg(d["il2"], n50), linestyle=ls, color="0.55")
    if test in ("input_step", "load_step"):
        ax[0].set_xlim(-2, 10)
    elif test == "startup":
        ax[0].set_xlim(-2, 40)
    ax[0].set_ylabel("$v_o$ (V)")
    ax[0].axhspan(VREF * (1 - REC_BAND), VREF * (1 + REC_BAND), color="0.9", lw=0)
    ax[0].legend(loc="best")
    if has_i:
        ax[1].set_ylabel("$i_{L1}$ (black), $i_{L2}$ (grey), A")
    ax[-1].set_xlabel("Time (ms)" if test.startswith("steady") else "Time from event (ms)")
    for a in ax:
        a.grid(True, lw=0.3, color="0.85")
    fig.tight_layout()
    base = os.path.join(outdir, f"fig_hil_{test}")
    fig.savefig(base + ".pdf")
    fig.savefig(base + ".png", dpi=300)


# ----------------------------------------------------------------- loop gain
def crossover(df):
    df = df.sort_values("f_Hz")
    f, db, ph = df["f_Hz"].to_numpy(), df["dB"].to_numpy(), np.unwrap(np.radians(df["deg"].to_numpy()))
    ph = np.degrees(ph)
    for k in range(1, len(f)):
        if db[k - 1] >= 0 > db[k]:
            a = db[k - 1] / (db[k - 1] - db[k])
            fc = 10 ** (np.log10(f[k - 1]) + a * (np.log10(f[k]) - np.log10(f[k - 1])))
            pm = 180 + ph[k - 1] + a * (ph[k] - ph[k - 1])
            pm = (pm + 180) % 360 - 180
            return fc, pm
    return np.nan, np.nan


def loop_gain(path, outdir):
    lg = pd.read_csv(path)
    rows = []
    for (s, loop), g in lg.groupby(["set", "loop"]):
        fc, pm = crossover(g)
        pf, ppm = PREDICTED.get((s, loop), (np.nan, np.nan))
        rows.append({"set": s, "loop": loop, "fc_meas_Hz": fc, "PM_meas_deg": pm,
                     "fc_pred_Hz": pf, "PM_pred_deg": ppm,
                     "fc_err_pct": (fc - pf) / pf * 100 if np.isfinite(pf) else np.nan,
                     "PM_err_deg": pm - ppm if np.isfinite(ppm) else np.nan})
    res = pd.DataFrame(rows)
    res.to_csv(os.path.join(outdir, "loop_gain_results.csv"), index=False)
    fig, ax = ieee_axes(2, 3.4)
    for (s, loop), g in lg.groupby(["set", "loop"]):
        g = g.sort_values("f_Hz")
        mk = "o" if loop == "current" else "s"
        ax[0].semilogx(g["f_Hz"], g["dB"], marker=mk, ms=3, linestyle=STYLE.get(s, "-"), color="k",
                       label=f"{SET_LABEL.get(s, s)}, {loop}")
        ax[1].semilogx(g["f_Hz"], np.degrees(np.unwrap(np.radians(g["deg"]))), marker=mk, ms=3,
                       linestyle=STYLE.get(s, "-"), color="k")
    ax[0].axhline(0, color="0.6", lw=0.5)
    ax[1].axhline(-180, color="0.6", lw=0.5)
    ax[0].set_ylabel("$|L|$ (dB)")
    ax[1].set_ylabel("$\\angle L$ (deg)")
    ax[1].set_xlabel("Frequency (Hz)")
    ax[0].legend(loc="best", fontsize=6)
    for a in ax:
        a.grid(True, which="both", lw=0.3, color="0.85")
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_hil_loopgain.pdf"))
    fig.savefig(os.path.join(outdir, "fig_hil_loopgain.png"), dpi=300)
    return res


# ----------------------------------------------------------------- LaTeX rows
def fmt(x, nd=2):
    return "--" if x is None or not np.isfinite(x) else f"{x:.{nd}f}"


def latex(table, lg, outdir):
    lines = ["% generated by hil_analysis.py - paste into Section VI", ""]
    st = table[table.test.isin(["input_step", "load_step"])]
    if not st.empty:
        lines.append("% Step tests: set & input-step dev (%) & recovery (ms) & load-step dev (%) & recovery (ms)")
        for s in st["set"].unique():
            a = st[(st["set"] == s) & (st.test == "input_step")]
            b = st[(st["set"] == s) & (st.test == "load_step")]
            g = lambda d, c: d[c].iloc[0] if (not d.empty and c in d) else np.nan
            lines.append(f"{SET_LABEL.get(s, s)} & {fmt(g(a, 'dev_pct'))} & {fmt(g(a, 'rec_ms'))} & "
                         f"{fmt(g(b, 'dev_pct'))} & {fmt(g(b, 'rec_ms'))}\\\\")
        lines.append("")
    ss = table[table.test.isin(["steady_180", "steady_250"])]
    if not ss.empty:
        lines.append("% Steady state: set & test & Vmean (V) & vo p-p (V) & I1 (A) & I2 (A) & M (%)")
        for _, r in ss.iterrows():
            lines.append(f"{SET_LABEL.get(r['set'], r['set'])} & {r['test']} & {fmt(r.get('Vmean'), 1)} & "
                         f"{fmt(r.get('Vpp'))} & {fmt(r.get('I1'))} & {fmt(r.get('I2'))} & {fmt(r.get('M_pct'))}\\\\")
        lines.append("")
    su = table[table.test == "startup"]
    if not su.empty:
        lines.append("% Start-up: set & overshoot (%) & settling 2% (ms)")
        for _, r in su.iterrows():
            lines.append(f"{SET_LABEL.get(r['set'], r['set'])} & {fmt(r.get('os_pct'))} & {fmt(r.get('ts_ms'))}\\\\")
        lines.append("")
    if lg is not None:
        lines.append("% Loop gain: set & loop & fc meas (Hz) & fc pred (Hz) & PM meas & PM pred")
        for _, r in lg.iterrows():
            lines.append(f"{SET_LABEL.get(r['set'], r['set'])} & {r['loop']} & {fmt(r.fc_meas_Hz, 0)} & "
                         f"{fmt(r.fc_pred_Hz, 0)} & {fmt(r.PM_meas_deg, 1)} & {fmt(r.PM_pred_deg, 1)}\\\\")
    with open(os.path.join(outdir, "hil_tables.tex"), "w") as fh:
        fh.write("\n".join(lines) + "\n")


# ----------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--loopgain", default=None, help="CSV with the loop-gain readings")
    a = ap.parse_args()
    files = sorted(os.path.join(a.folder, f) for f in os.listdir(a.folder) if f.lower().endswith(".csv")
                   and not f.lower().startswith("loop_gain"))
    outdir = os.path.join(a.folder, "analysis")
    os.makedirs(outdir, exist_ok=True)
    rows, groups = [], {}
    for f in files:
        try:
            d = read_capture(f)
        except Exception as e:                                   # noqa: BLE001
            print(f"skip {os.path.basename(f)}: {e}")
            continue
        if "vout" not in d:
            print(f"skip {os.path.basename(f)}: no Vout column")
            continue
        test = classify(os.path.basename(f))
        m = metrics(d, test)
        m.update({"file": os.path.basename(f), "set": gain_set(f), "test": test})
        rows.append(m)
        groups.setdefault(test, []).append(f)
        print(f"{os.path.basename(f):32s} {test:11s} " +
              " ".join(f"{k}={v:.3g}" for k, v in m.items() if isinstance(v, float) and np.isfinite(v)))
    if not rows:
        sys.exit("No usable CSV files found.")
    table = pd.DataFrame(rows)
    first = ["file", "set", "test"]
    table = table[first + [c for c in table.columns if c not in first]]
    table.to_csv(os.path.join(outdir, "hil_metrics.csv"), index=False)
    for test, fl in groups.items():
        plot_test(fl, test, outdir)
    lg = loop_gain(a.loopgain, outdir) if a.loopgain else None
    latex(table, lg, outdir)
    print(f"\nWritten to {outdir}")


if __name__ == "__main__":
    main()
