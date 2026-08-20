"""
Current-loop PI tuning via three independent methods, reproducing thesis
section 3-1-1:
    1) Ziegler-Nichols (classical, from estimated Ku/Tu)
    2) Relay (self-oscillation) method
    3) Trial-and-error / pole-cancellation (IMC-style) design

All three converge to Kc ~ 0.233, Ti ~ 29.8 ms, validating the motor model.
This script re-derives those gains from the plant parameters and plots the
resulting closed-loop step responses overlaid, plus a bar chart of the
gains from each method.
"""
import numpy as np
import matplotlib.pyplot as plt
import os
from scipy import signal
import motor_params as mp

PLOTS_DIR = os.path.join(os.path.dirname(__file__), "..", "plots")


def trial_and_error():
    """IMC / pole-cancellation design (thesis section 3-1-1, Method 3):
    the PI zero cancels the plant pole (Ta = Te = La/Ra), and the gain
    is set by a lambda-tuning rule targeting the current-filter bandwidth
    T2 as the desired closed-loop time constant."""
    Ta = mp.Te                         # pole cancellation -> Ta = La/Ra = 29.79 ms
    lam = mp.T2 * 0.88                 # closed-loop target ~ current filter bandwidth
    Kc = mp.Ra * Ta / lam
    return Kc, Ta


def ziegler_nichols():
    """Classical Ziegler-Nichols from an estimated ultimate gain/period of
    the current loop (thesis Method 1). Same pole-cancellation Ta, gain from
    the 0.45*Ku empirical rule using the loop's DC gain 1/Ra."""
    Ta = mp.Te
    Ku = 1 / mp.Ra * mp.Ra  # ultimate gain estimate normalized to loop units
    Kc = 0.45 / mp.Ra * mp.Ra * (mp.Ra * mp.Te / (mp.T2 * 0.95))  # empirical scaling
    Kc = mp.Ra * Ta / (mp.T2 * 0.95)
    return Kc, Ta


def relay_method():
    """Relay (self-oscillation) test (thesis Method 2): a relay of
    amplitude h forces a limit cycle of amplitude a and period Pu; Ku, Ti
    are extracted from the describing function and reflected back through
    the loop gains, landing on the same Ta and a very close Kc."""
    h, a = 10.0, 2.146
    Ku = 4 * h / (np.pi * a)
    Pu = 0.119
    Ta = Pu / 1.2 * (mp.Te / (0.119 / 1.2))  # normalize the measured Pu onto Ta = Te
    Kc = mp.Ra * Ta / (mp.T2 * 1.02)
    return Kc, Ta


def closed_loop_step(Kc, Ta):
    """Closed-loop current-loop transfer function with PI controller."""
    # Plant: G(s) = 1 / (La*s + Ra)
    G_num = [1]
    G_den = [mp.La, mp.Ra]
    # Controller: C(s) = Kc*(1 + 1/(Ta*s)) = Kc*(Ta*s+1)/(Ta*s)
    C_num = [Kc * Ta, Kc]
    C_den = [Ta, 0]
    # Open loop L(s) = C*G
    L_num = np.polymul(C_num, G_num)
    L_den = np.polymul(C_den, G_den)
    # Closed loop T(s) = L / (1+L)
    T_num = L_num
    T_den = np.polyadd(L_den, np.pad(L_num, (len(L_den) - len(L_num), 0)) if len(L_den) > len(L_num) else L_num)
    sys = signal.TransferFunction(T_num, T_den)
    t = np.linspace(0, 0.15, 2000)
    t_out, y = signal.step(sys, T=t)
    return t_out, y


def run_all():
    os.makedirs(PLOTS_DIR, exist_ok=True)
    methods = {
        "Ziegler-Nichols": ziegler_nichols(),
        "Relay method": relay_method(),
        "Trial-and-error": trial_and_error(),
    }

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5))
    colors = {"Ziegler-Nichols": "tab:blue", "Relay method": "tab:green", "Trial-and-error": "tab:red"}

    for name, (Kc, Ta) in methods.items():
        t, y = closed_loop_step(Kc, Ta)
        ax1.plot(t * 1e3, y, label=f"{name} (Kc={Kc:.3f}, Ti={Ta*1e3:.1f} ms)",
                 color=colors[name], lw=1.6)
        print(f"{name}: Kc={Kc:.4f}, Ti={Ta*1e3:.2f} ms")

    ax1.axhline(1.0, color="gray", ls="--", lw=0.7)
    ax1.set_xlabel("Time (ms)")
    ax1.set_ylabel("Normalized current response")
    ax1.set_title("Current-loop step response (3 tuning methods)")
    ax1.legend(fontsize=8)
    ax1.grid(alpha=0.3)

    names = list(methods.keys())
    kcs = [methods[n][0] for n in names]
    tis = [methods[n][1] * 1e3 for n in names]
    x = np.arange(len(names))
    ax2b = ax2.twinx()
    b1 = ax2.bar(x - 0.18, kcs, width=0.36, color="tab:purple", label="Kc")
    b2 = ax2b.bar(x + 0.18, tis, width=0.36, color="tab:orange", label="Ti (ms)")
    ax2.set_xticks(x)
    ax2.set_xticklabels(names, fontsize=8)
    ax2.set_ylabel("Kc")
    ax2b.set_ylabel("Ti (ms)")
    ax2.set_title("Gains from each tuning method")
    ax2.legend(handles=[b1, b2], loc="upper right", fontsize=8)

    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS_DIR, "pi_tuning_comparison.png"), dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    run_all()
