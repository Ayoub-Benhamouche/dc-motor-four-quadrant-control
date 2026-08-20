"""
Motor and drive parameters, taken from the Master's thesis:
"Commande d'un moteur a courant continu par hacheur" (UBMA, 2025).

Separately excited DC motor plate: 320 kW, 440 V DC, base speed 55 rad/s.
"""

# --- Main drive motor (320 kW / 440 V) ---
J = 85.0            # Rotor moment of inertia [kg.m^2]
Km = 9.0             # Torque / back-EMF constant [N.m/A] or [V.s/rad]
Ra = 0.0241          # Armature resistance [Ohm]
La = 0.718e-3        # Armature inductance [H]
I_rated = 715.0      # Rated armature current [A]
I_max = 1000.0       # Max current limit [A]
V_supply = 440.0     # DC bus / supply voltage [V]
omega_base = 55.0    # Base (rated) speed [rad/s]

T1 = 25e-3           # Speed feedback filter time constant [s]
T2 = 3.5e-3          # Current feedback filter time constant [s]

# Electrical & mechanical time constants
Te = La / Ra                 # ~2.98 ms armature electrical time constant
Tm = J * Ra / (Km ** 2)       # ~2.53e-2 s mechanical time constant

# --- PI controller gains, converged on by all 3 tuning methods (see pi_tuning_comparison.py) ---
CURRENT_PI = dict(Kc=0.233, Ti=29.79e-3)   # current loop
SPEED_PI = dict(Kn=8.15e-3, Tn=125e-3)      # speed loop

# --- Small demo motor used in the thesis for the open-loop block diagram (chapter 1) ---
DEMO_MOTOR = dict(kphi=0.284, R=1.2, Te=0.15, f=0.6e-2, Tm=0.4)

RATED_TORQUE = Km * I_rated  # N.m, for scaling load-torque disturbances in sim
