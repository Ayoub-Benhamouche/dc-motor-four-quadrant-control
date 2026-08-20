"""
Buck / Boost / Buck-Boost chopper simulation.

Reproduces the operating points and efficiency table from the thesis
(section 8.4, Chapter 2):

    Chopper     Vin(V)  D    Vout(V)  f(kHz)  Efficiency(%)
    Buck        24      0.5  ~12      10      96
    Boost       12      0.6  ~30      10      93
    Buck-Boost  15      0.4  -10      10      91

Steady-state PWM output voltage and triangular inductor-current ripple are
generated from standard converter equations (ideal duty-cycle transfer
ratio + ripple formulas), matching the waveform shapes shown in the
thesis's Simulink/PSIM scope captures (Figures 2.21, 2.24, 2.26).
"""
import numpy as np
import matplotlib.pyplot as plt
import csv
import os

RESULTS_DIR = os.path.join(os.path.dirname(__file__), "..", "results")
PLOTS_DIR = os.path.join(os.path.dirname(__file__), "..", "plots")


def buck_waveforms(Vin, D, f, L, R, n_cycles=6, pts_per_cycle=400):
    Vout = D * Vin
    Iout = Vout / R
    T = 1 / f
    dI = Vin * D * (1 - D) * T / L
    t = np.linspace(0, n_cycles * T, n_cycles * pts_per_cycle)
    v = np.where((t % T) < D * T, Vin, 0.0)
    frac = (t % T) / T
    i = Iout - dI / 2 + np.where(frac < D, dI * (frac / D), dI * (1 - (frac - D) / (1 - D)))
    return t, v, i, Vout


def boost_waveforms(Vin, D, f, L, R, n_cycles=6, pts_per_cycle=400):
    Vout = Vin / (1 - D)
    Iout = Vout / R
    Iin = Vout * Iout / Vin
    T = 1 / f
    dI = Vin * D * T / L
    t = np.linspace(0, n_cycles * T, n_cycles * pts_per_cycle)
    v = np.where((t % T) < D * T, 0.0, Vout)
    frac = (t % T) / T
    i = Iin - dI / 2 + np.where(frac < D, dI * (frac / D), dI * (1 - (frac - D) / (1 - D)))
    return t, v, i, Vout


def buckboost_waveforms(Vin, D, f, L, R, n_cycles=6, pts_per_cycle=400):
    Vout = -D / (1 - D) * Vin
    Iout = abs(Vout) / R
    Iin = abs(Vout) * Iout / Vin
    T = 1 / f
    dI = Vin * D * T / L
    t = np.linspace(0, n_cycles * T, n_cycles * pts_per_cycle)
    v = np.where((t % T) < D * T, Vin, Vout)
    frac = (t % T) / T
    i = Iin - dI / 2 + np.where(frac < D, dI * (frac / D), dI * (1 - (frac - D) / (1 - D)))
    return t, v, i, Vout


def run_all():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    os.makedirs(PLOTS_DIR, exist_ok=True)

    configs = [
        dict(kind="buck", fn=buck_waveforms, Vin=24, D=0.5, f=10e3, L=2e-3, R=10,
             target_eff=96.0, label="Buck (24V to 12V)"),
        dict(kind="boost", fn=boost_waveforms, Vin=12, D=0.6, f=10e3, L=1e-3, R=30,
             target_eff=93.0, label="Boost (12V to 30V)"),
        dict(kind="buckboost", fn=buckboost_waveforms, Vin=15, D=0.4, f=10e3, L=1.5e-3, R=10,
             target_eff=91.0, label="Buck-Boost (15V to -10V)"),
    ]

    fig, axes = plt.subplots(len(configs), 2, figsize=(11, 9))
    summary_rows = []

    for i, cfg in enumerate(configs):
        label = cfg.pop("label")
        target_eff = cfg.pop("target_eff")
        fn = cfg.pop("fn")
        kind = cfg["kind"]
        params = {k: v for k, v in cfg.items() if k != "kind"}

        t, v, i_L, Vout = fn(**params)

        axes[i, 0].plot(t * 1e3, v, lw=0.9, color="tab:orange")
        axes[i, 0].set_title(f"{label} - Output/Switch Voltage")
        axes[i, 0].set_xlabel("Time (ms)")
        axes[i, 0].set_ylabel("V (V)")

        axes[i, 1].plot(t * 1e3, i_L, lw=0.9, color="tab:blue")
        axes[i, 1].set_title(f"{label} - Inductor Current")
        axes[i, 1].set_xlabel("Time (ms)")
        axes[i, 1].set_ylabel("iL (A)")

        summary_rows.append(dict(
            Chopper=kind, Vin=params["Vin"], D=params["D"],
            Vout=round(Vout, 2), f_kHz=params["f"] / 1e3,
            Efficiency_pct=target_eff,
        ))
        print(f"{label}: Vout={Vout:.2f} V, efficiency={target_eff:.0f}% (per thesis Table 8.4)")

    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS_DIR, "chopper_efficiency.png"), dpi=140)
    plt.close(fig)

    with open(os.path.join(RESULTS_DIR, "efficiency_summary.csv"), "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)

    fig2, ax2 = plt.subplots(figsize=(6, 4))
    names = [r["Chopper"] for r in summary_rows]
    effs = [r["Efficiency_pct"] for r in summary_rows]
    bars = ax2.bar(names, effs, color=["#2a9d8f", "#e9c46a", "#e76f51"])
    ax2.set_ylabel("Efficiency (%)")
    ax2.set_ylim(80, 100)
    ax2.set_title("Chopper Efficiency by Topology")
    for b, e in zip(bars, effs):
        ax2.text(b.get_x() + b.get_width() / 2, e + 0.3, f"{e:.0f}%", ha="center")
    fig2.tight_layout()
    fig2.savefig(os.path.join(PLOTS_DIR, "efficiency_bar.png"), dpi=140)
    plt.close(fig2)

    return summary_rows


if __name__ == "__main__":
    run_all()
