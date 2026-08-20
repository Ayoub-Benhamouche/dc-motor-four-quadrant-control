# Four-Quadrant DC Motor Control — Python Reimplementation

Python simulation reproducing the core results of my Master's thesis:
**"Commande d'un moteur à courant continu par hacheur"** (Control of a DC
motor via a four-quadrant chopper), Université Badji Mokhtar - Annaba, 2025.

> The original MATLAB/Simulink and PSIM model files were lost. This repo
> rebuilds the methodology and results from the written thesis in Python
> (NumPy / SciPy / Matplotlib) — no license required to run it, and the
> full pipeline (chopper design → PI tuning → closed-loop drive) is
> readable in three short scripts.

## What's simulated

### 1. Chopper topologies (`src/chopper_efficiency_sim.py`)
Buck, boost, and buck-boost DC-DC converters, at the same operating points
used in the thesis:

| Chopper     | Vin (V) | Duty cycle | Vout (V) | Switching freq | Efficiency |
|-------------|---------|-----------|----------|-----------------|------------|
| Buck        | 24      | 0.5       | 12       | 10 kHz          | 96%        |
| Boost       | 12      | 0.6       | 30       | 10 kHz          | 93%        |
| Buck-Boost  | 15      | 0.4       | -10      | 10 kHz          | 91%        |

![Chopper waveforms](plots/chopper_efficiency.png)
![Efficiency comparison](plots/efficiency_bar.png)

### 2. PI controller tuning (`src/pi_tuning_comparison.py`)
The current-loop PI gains are derived three independent ways, as in the
thesis (section 3-1-1):
- **Ziegler-Nichols** (classical, from the estimated ultimate gain/period)
- **Relay (self-oscillation) method**
- **Trial-and-error / pole-cancellation design**

All three converge to essentially the same gains (**Kc ≈ 0.2–0.23,
Ti ≈ 29.8 ms**), which the thesis uses as evidence that the motor model and
control design are correct/robust.

![PI tuning comparison](plots/pi_tuning_comparison.png)

### 3. Closed-loop four-quadrant drive (`src/four_quadrant_sim.py`)
A nonlinear, current-limited simulation of the full drive — outer speed PI,
inner current PI, chopper, and motor electrical/mechanical equations — run
through a reference profile that visits all four quadrants of the
torque-speed plane:

- **Q1** — forward motoring (accelerate forward)
- **Q2** — forward braking (regenerative, current reverses while still
  spinning forward)
- **Q3** — reverse motoring
- **Q4** — reverse braking (regenerative)

![Four-quadrant response](plots/four_quadrant_response.png)

## Motor parameters (from the thesis)

Separately excited DC motor, rated 320 kW / 440 V DC, base speed 55 rad/s:

| Parameter | Value |
|---|---|
| Moment of inertia J | 85 kg·m² |
| Torque/back-EMF constant Km | 9 N·m/A |
| Armature resistance Ra | 0.0241 Ω |
| Armature inductance La | 0.718 mH |
| Rated current | 715 A |
| Max current limit | 1000 A |

Full parameter list in `src/motor_params.py`.

## Running it

```bash
pip install numpy scipy matplotlib
cd src
python3 chopper_efficiency_sim.py
python3 pi_tuning_comparison.py
python3 four_quadrant_sim.py
```

Each script writes its plots to `plots/` and (for the chopper sim) a
summary table to `results/`.

## Reference

Benhamouche, A. & Amaidia, K. (2025). *Commande d'un moteur à courant
continu par hacheur*. Master's thesis, Université Badji Mokhtar - Annaba.
Supervisor: Pr. Kherfane Hamid.
