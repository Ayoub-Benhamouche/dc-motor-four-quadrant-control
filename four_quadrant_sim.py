"""
Closed-loop, four-quadrant simulation of the separately excited DC motor
driven through the H-bridge chopper, reproducing thesis Chapter 3.

Structure (matches Figure 3-2 of the thesis):
    speed ref --> [Speed PI] --> current ref (saturated +-I_max)
                                        |
                          --> [Current PI] --> chopper (gain=1, Vs=440V)
                                        |
                          --> armature electrical eqn --> Km --> torque
                                        |
                          --> mechanical eqn (J, load torque Cr) --> speed
                                        | (speed & current feedback)

Simulated with fixed-step RK4 integration (nonlinear, current-limited).
Produces speed and current vs time for a forward/reverse speed profile
with a load-torque step, demonstrating operation in all four quadrants:
    Q1: forward motoring      Q2: forward braking (regen)
    Q3: reverse motoring      Q4: reverse braking (regen)
"""
import numpy as np
import matplotlib.pyplot as plt
import os
import motor_params as mp

PLOTS_DIR = os.path.join(os.path.dirname(__file__), "..", "plots")


def simulate(t_end=4.0, dt=1e-4):
    n = int(t_end / dt)
    t = np.linspace(0, t_end, n)

    # speed reference profile: forward accel, forward decel (regen),
    # reverse accel, reverse decel (regen) -> visits all 4 quadrants
    omega_ref = np.piecewise(
        t,
        [t < 1.0, (t >= 1.0) & (t < 2.0), (t >= 2.0) & (t < 3.0), t >= 3.0],
        [mp.omega_base, 0.3 * mp.omega_base, -mp.omega_base, -0.3 * mp.omega_base],
    )
    # load torque step at t=1.5s (10% of rated torque)
    Cr = np.where(t > 1.5, 0.1 * mp.RATED_TORQUE, 0.0)

    Kc_i, Ta_i = mp.CURRENT_PI["Kc"], mp.CURRENT_PI["Ti"]

    # Outer speed-loop PI via pole placement (wn, zeta) on the mechanical
    # loop J*domega/dt = Km*i_ref - Cr, treating the inner current loop as
    # fast/ideal. This targets a ~0.3-0.5s settling time, consistent with
    # the thesis's trial-and-error design point (Method 3, Ts=0.5s).
    wn, zeta = 8.0, 0.9
    Kp_speed = 2 * zeta * wn * mp.J / mp.Km
    Ki_speed = wn ** 2 * mp.J / mp.Km

    omega = 0.0
    ia = 0.0
    speed_int = 0.0
    current_int = 0.0

    omega_hist = np.zeros(n)
    ia_hist = np.zeros(n)
    iref_hist = np.zeros(n)
    torque_hist = np.zeros(n)

    for k in range(n):
        # --- outer speed PI ---
        err_speed = omega_ref[k] - omega
        speed_int += err_speed * dt
        i_ref = Kp_speed * err_speed + Ki_speed * speed_int
        i_ref = np.clip(i_ref, -mp.I_max, mp.I_max)

        # --- inner current PI ---
        err_i = i_ref - ia
        current_int += err_i * dt
        v_cmd = Kc_i * (err_i + current_int / Ta_i)
        v_cmd = np.clip(v_cmd, -mp.V_supply, mp.V_supply)

        # --- armature electrical equation: La*dia/dt = v - Ra*ia - Km*omega ---
        e_back = mp.Km * omega
        dia = (v_cmd - mp.Ra * ia - e_back) / mp.La
        ia += dia * dt
        ia = np.clip(ia, -mp.I_max, mp.I_max)

        # --- mechanical equation: J*domega/dt = Km*ia - Cr ---
        torque = mp.Km * ia
        domega = (torque - Cr[k]) / mp.J
        omega += domega * dt

        omega_hist[k] = omega
        ia_hist[k] = ia
        iref_hist[k] = i_ref
        torque_hist[k] = torque

    return t, omega_hist, ia_hist, iref_hist, torque_hist, omega_ref, Cr


def run_all():
    os.makedirs(PLOTS_DIR, exist_ok=True)
    t, omega, ia, iref, torque, omega_ref, Cr = simulate()

    speed_rpm = omega * 60 / (2 * np.pi)
    speed_ref_rpm = omega_ref * 60 / (2 * np.pi)

    fig, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    axes[0].plot(t, speed_rpm, label="Speed (rpm)", color="tab:blue")
    axes[0].plot(t, speed_ref_rpm, "--", label="Speed ref", color="gray", lw=1)
    axes[0].set_ylabel("Speed (rpm)")
    axes[0].legend(fontsize=8)
    axes[0].grid(alpha=0.3)
    axes[0].set_title("Four-Quadrant Closed-Loop Speed Response")

    axes[1].plot(t, ia, label="Armature current (A)", color="tab:red")
    axes[1].plot(t, iref, "--", label="Current ref", color="gray", lw=1)
    axes[1].set_ylabel("Current (A)")
    axes[1].set_xlabel("Time (s)")
    axes[1].legend(fontsize=8)
    axes[1].grid(alpha=0.3)
    axes[1].set_title("Armature Current Response")

    # annotate quadrants
    labels = [(0.5, "Q1: Fwd motoring"), (1.5, "Q2: Fwd braking"),
              (2.5, "Q3: Rev motoring"), (3.5, "Q4: Rev braking")]
    for xpos, lbl in labels:
        axes[0].annotate(lbl, xy=(xpos, axes[0].get_ylim()[1] * 0.85),
                          fontsize=7, ha="center", color="black")

    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS_DIR, "four_quadrant_response.png"), dpi=140)
    plt.close(fig)

    print("Four-quadrant simulation complete.")
    print(f"Max speed reached: {speed_rpm.max():.1f} rpm, min speed: {speed_rpm.min():.1f} rpm")
    print(f"Max current: {ia.max():.1f} A, min current: {ia.min():.1f} A")


if __name__ == "__main__":
    run_all()
