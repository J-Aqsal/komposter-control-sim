"""Simulasi drum komposter: PID-ZN vs PID-TL vs Fuzzy. Jalankan: python main.py [--config config.json]"""
import argparse
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from controllers import PID, Fuzzy, relay_autotune, tune_tl, tune_zn
from plant import Plant

METHODS = ["PID-ZN", "PID-TL", "Fuzzy"]
COLORS = {"PID-ZN": "#d62728", "PID-TL": "#1f77b4", "Fuzzy": "#2ca02c"}
VARS = {"temp": ("Suhu", "°C"), "o2": ("O2", "%"), "co2": ("CO2", "%")}


def simulate(cfg, var, ctrl):
    p = Plant(var, cfg)
    rows = []
    for k in range(int(p.duration / p.dt)):
        e = p.error()
        u = ctrl.step(e, p.dt)
        t = k * p.dt
        pv_before = p.pv
        on, val = p.step(u)
        rows.append((t, p.sp, pv_before, e, u, on, val))
    return p, np.array(rows)  # kolom: t, sp, pv, e, u, on, val


def metrics(p, r):
    t, pv, e = r[:, 0], r[:, 2], r[:, 3]
    step = p.sp - p.pv0
    prog = (pv - p.pv0) / step  # 0 -> 1 menuju SP, arah-agnostik

    def first(th):
        i = np.argmax(prog >= th)
        return float(t[i]) if prog[i] >= th else float("nan")

    out_band = np.abs(pv - p.sp) > 0.02 * abs(p.sp)
    settle = float(t[np.where(out_band)[0][-1]] + p.dt) if out_band.any() else 0.0
    if out_band[-1]:
        settle = float("nan")  # tidak pernah settle
    tail = max(len(t) // 10, 1)
    ip = int(np.argmax(prog))
    return {
        "response_s": first(0.632),
        "rise_s": first(0.9) - first(0.1),
        "peak_s": float(t[ip]),
        "overshoot_pct": max(0.0, (prog.max() - 1) * 100),
        "settling_s": settle,
        "sse": abs(float(np.mean(e[-tail:]))),
        "iae": float(np.sum(np.abs(e)) * p.dt),
        "ise": float(np.sum(e ** 2) * p.dt),
    }


def tune_fuzzy(cfg, var, span, pu):
    best = None
    for g in (0.25, 0.5, 1, 2, 4, 8, 16, 32):
        _, r = simulate(cfg, var, Fuzzy(span, pu, g))
        iae = np.sum(np.abs(r[:, 3]))
        if best is None or iae < best[0]:
            best = (iae, g)
    return best[1]


def save_csv(path, header, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def fmt(x, nd=1):
    return "n/a" if x != x else f"{x:.{nd}f}"


def plot_var(var, p, runs, mets, out):
    name, unit = VARS[var]
    tm = 1 / 60  # detik -> menit
    fig = plt.figure(figsize=(11, 10))
    gs = fig.add_gridspec(3, 1, height_ratios=[3, 2, 1.3])
    ax1, ax2, ax3 = (fig.add_subplot(g) for g in gs)
    for m in METHODS:
        r = runs[m]
        ax1.plot(r[:, 0] * tm, r[:, 2], color=COLORS[m], label=m, lw=1.6)
        ax2.plot(r[:, 0] * tm, r[:, 3], color=COLORS[m], label=m, lw=1.4)
    ax1.axhline(p.sp, color="k", ls="--", lw=1, label=f"Setpoint ({p.sp:g})")
    ax1.axhspan(p.sp * 0.98, p.sp * 1.02, color="gray", alpha=0.15, label="Band ±2% (settling)")
    ax1.set(title=f"{name}: respons terhadap setpoint (awal {p.pv0:g} → SP {p.sp:g})",
            ylabel=f"{name} ({unit})")
    ax2.axhline(0, color="k", lw=0.8)
    ax2.set(title="Error (makin dekat 0 makin baik)", xlabel="Waktu (menit)", ylabel=f"Error ({unit})")
    for a in (ax1, ax2):
        a.grid(alpha=0.3)
        a.legend(loc="best", fontsize=8)
    ax3.axis("off")
    cols = ["Response (s)", "Rise (s)", "Peak time (s)", "Overshoot (%)", "Settling (s)", "SS error", "IAE"]
    keys = ["response_s", "rise_s", "peak_s", "overshoot_pct", "settling_s", "sse", "iae"]
    cells = [[fmt(mets[m][k], 3 if k == "sse" else 1) for k in keys] for m in METHODS]
    tb = ax3.table(cellText=cells, rowLabels=METHODS, colLabels=cols, loc="center")
    tb.scale(1, 1.6)
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"{var}_response.png"), dpi=120)
    plt.close(fig)


def conclude(allm, tuning):
    """Peringkat per variabel: rata-rata rank IAE, settling, overshoot, SS error (kecil = baik)."""
    lines = ["KESIMPULAN (berdasarkan IAE, settling time, overshoot, steady-state error)", ""]
    for var, mets in allm.items():
        score = dict.fromkeys(METHODS, 0.0)
        for k in ("iae", "settling_s", "overshoot_pct", "sse"):
            vals = {m: (mets[m][k] if mets[m][k] == mets[m][k] else float("inf")) for m in METHODS}
            for rank, m in enumerate(sorted(METHODS, key=lambda x: vals[x])):
                score[m] += rank
        order = sorted(METHODS, key=lambda m: score[m])
        b = order[0]
        lines.append(f"- {VARS[var][0]}: paling baik {b} "
                     f"(IAE {mets[b]['iae']:.1f}, settling {fmt(mets[b]['settling_s'])} s, "
                     f"overshoot {mets[b]['overshoot_pct']:.1f}%, SS error {mets[b]['sse']:.3f}). "
                     f"Urutan: {' > '.join(order)}")
    lines += ["", "HASIL TUNING (Ki = Kp/Ti, Kd = Kp*Td)", ""]
    for var, t in tuning.items():
        lines.append(f"- {VARS[var][0]}: Ku = {t['ku']:.3f}, Pu = {t['pu']:.1f} s (dari relay auto-tune)")
        for m in ("PID-ZN", "PID-TL"):
            kp, ki, kd = t[m]
            lines.append(f"    {m}: Kp = {kp:.3f}, Ki = {ki:.5f}, Kd = {kd:.2f}  "
                         f"(Ti = {kp / ki:.1f} s, Td = {kd / kp:.1f} s)")
        lines.append(f"    Fuzzy: skala keluaran g = {t['g']:g}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="config.json")
    ap.add_argument("--out", default="output")
    a = ap.parse_args()
    cfg = json.load(open(a.config))
    os.makedirs(a.out, exist_ok=True)

    header = ["t", "sp", "pv", "error", "u", "actuator_on", "actuator_value"]
    allm, mrows, tuning = {}, [], {}
    for var in VARS:
        ku, pu = relay_autotune(cfg, var)
        p0 = Plant(var, cfg)
        ctrls = {
            "PID-ZN": PID(*tune_zn(ku, pu)),
            "PID-TL": PID(*tune_tl(ku, pu)),
            "Fuzzy": Fuzzy(abs(p0.sp - p0.pv0), pu, tune_fuzzy(cfg, var, abs(p0.sp - p0.pv0), pu)),
        }
        tuning[var] = {"ku": ku, "pu": pu, "PID-ZN": tune_zn(ku, pu), "PID-TL": tune_tl(ku, pu), "g": ctrls["Fuzzy"].g}
        print(f"[{var}] Ku={ku:.3f} Pu={pu:.1f}s  ZN={tune_zn(ku, pu)}  TL={tune_tl(ku, pu)}  fuzzy g={ctrls['Fuzzy'].g}")
        runs, mets = {}, {}
        for m in METHODS:
            p, r = simulate(cfg, var, ctrls[m])
            runs[m], mets[m] = r, metrics(p, r)
            save_csv(os.path.join(a.out, f"{m}_{var}.csv"), header, r.tolist())
            mrows.append([var, m] + list(mets[m].values()))
        allm[var] = mets
        plot_var(var, p, runs, mets, a.out)

    save_csv(os.path.join(a.out, "metrics.csv"), ["variable", "method"] + list(mets[METHODS[0]].keys()), mrows)
    text = conclude(allm, tuning)
    open(os.path.join(a.out, "kesimpulan.txt"), "w", encoding="utf-8").write(text)
    print("\n" + text)


if __name__ == "__main__":
    main()
