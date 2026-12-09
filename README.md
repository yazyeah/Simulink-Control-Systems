# Continuous-Time Dynamical Systems & Control in MATLAB/Simulink

[![MATLAB](https://img.shields.io/badge/MATLAB-R2025b-0076A8?style=flat-square)](https://www.mathworks.com/)
[![Simulink](https://img.shields.io/badge/Simulink-25.2-D95319?style=flat-square)](https://www.mathworks.com/products/simulink.html)
[![Models](https://img.shields.io/badge/Simulink%20Models-19%20.slx-2E7D32?style=flat-square)](#repository-structure)
[![Domain](https://img.shields.io/badge/Domain-Control%20%26%20Dynamics-4A5568?style=flat-square)](#system-benchmarks)

Programmatic **MATLAB/Simulink** models, analytical verification routines, quantitative benchmark datasets, and high-resolution (400 DPI) Simulink architectures and simulation figures covering linear feedback control, non-minimum-phase chemical reactors, nonlinear forced oscillators, power-grid frequency regulation, electromechanical drive nonlinearities, active third-order electronic circuits, vehicle suspension dynamics, and third-order DC servo position control.

---

## System Benchmarks

All linear time-invariant (LTI) models are verified pointwise against closed-form analytical solutions, Laplace transfer-function algebra, and state-space linearisation (`linmod` / `ss2tf`); nonlinear benchmarks are evaluated across multiple ODE solvers, relative tolerances, and excitation amplitudes.

| Dynamical System | Key Physical & Control Result | Verification Metric |
| :--- | :--- | :--- |
| **Linear Closed-Loop PI** | Increasing gain (`K = 2.5 → 5.0`) reduces rise time by `38.3%` while raising overshoot (`9.59% → 35.37%`) | `linmod` / `ss2tf` error: **`9.59 × 10⁻¹²`** |
| **Van de Vusse CSTR (Non-Minimum-Phase)** | Series Real PID (`α = 0.10`) eliminates overshoot (`0%`) and cuts peak derivative kick by **`37.5%`** (`30.24 → 18.90`) | TF vs. State-Space: **`1.85 × 10⁻⁵`**; PI equiv.: **`2.11 × 10⁻¹⁵`** |
| **Nonlinear Forced Oscillator** | For `u₀ = 0.9`, tightening `RelTol` (`10⁻³ → 10⁻⁵`) locks `ode45`/`ode23`/`ode113` onto a periodic limit cycle; `u₀ = 2.0` remains sensitive | Benchmarked vs. `ode45` (`RelTol = 10⁻⁹`) |
| **Turbo-Alternator Frequency Control** | Supplementary integral AGC eliminates `-1.1765 mHz` load-step droop and improves nadir (`-1.535 → -1.354 mHz`) | Polynomial TF vs. Simulink: **`6.41 × 10⁻⁹ Hz`** |
| **Motor–Gear Nonlinearities** | Saturation halves velocity (`0.5000`); dead zone attenuates angle by `53.1%`; backlash drops peak `33.0%` (`A = 1`) vs. `6.6%` (`A = 5`); anti-windup cuts OS `89.6% → 2.67%` | Linear vs. nonlinear & odd-harmonic FFT |
| **Buffered 3rd-Order Active Circuit** | Nominal monotonic response (`0%` OS, `t_s = 3.874 s`); `R₁ = 0 Ω` sustained oscillation; `R₁ = 100 Ω` slow lag (`98.81 s`); `L = 1 H` `6.53%` OS | `linmod` exact `8 / (s³ + 3s² + 10s + 8)` (**`3.19 × 10⁻⁸ V`**) |
| **Quarter-Car Passive Suspension (2nd-Order)** | `ω_n = 8.0 rad/s` over a `10 cm` speed bump achieves minimum RMS comfort acceleration **`1.808 m/s²`** at `ζ = 0.707` | Closed-form step error: **`2.34 × 10⁻¹²`** |
| **DC Servo Position Control (3rd-Order)** | Retains armature inductance to expose Routh stability limit **`K_p,crit = 4.55`** missed by 2nd-order reduction; PID + anti-windup cuts saturation OS **`14.63% → 0.00%`** | Exact Routh–Hurwitz & root-locus crossing (`5.916 rad/s`) |

---

## Featured Simulink Architectures & Corresponding Results

Each system pairs a full-width Simulink model architecture directly above its corresponding simulation results for clear readability across both desktop and mobile screens.

### 1. Van de Vusse CSTR — Real Analog Interacting PID

Cascaded filtered Real PID (`α = 0.10`) eliminates PI overshoot (`11.41% → 0.00%`), reduces IAE (`1.208 → 1.108`), and cuts initial actuator derivative kick by **37.5%** (`30.24 → 18.90 min⁻¹`) on the non-minimum-phase reactor.

$$
G_{c,\mathrm{real}}(s) = k_c \left(\frac{\tau_I s + 1}{\tau_I s}\right)\left(\frac{\tau_D s + 1}{\alpha \tau_D s + 1}\right)
$$

<p align="center">
  <img src="figures/diagrams/vandevusse_real_pid.png" width="76%" alt="Van de Vusse Real PID Simulink Architecture"/><br/>
  <sub><i>Simulink Architecture — Unmasked Interacting Real PID Subsystem</i></sub>
</p>
<p align="center">
  <img src="figures/plots/vandevusse_pid_comparison.png" width="88%" alt="Van de Vusse PID Comparison Results"/><br/>
  <sub><i>Simulation Result — Closed-Loop Concentration Tracking, Derivative-Kick Mitigation, and IAE</i></sub>
</p>

---

### 2. Nonlinear Forced Oscillator — Solver & Tolerance Sensitivity

Integrator-chain architecture illustrating how sign-switching damping and multi-well restoring force trigger inter-solver divergence at `RelTol = 10⁻³`, convergence onto a unique periodic attractor at `RelTol = 10⁻⁵` for `u₀ = 0.9`, and persistent chaotic sensitivity at `u₀ = 2.0`.

$$
\ddot{x} + \sin(\dot{x})\,\dot{x} + \cos(x)\,x = u_0, \qquad x(0) = 0, \quad \dot{x}(0) = 0
$$

<p align="center">
  <img src="figures/diagrams/nonlinear_forced_ode.png" width="80%" alt="Nonlinear Forced ODE Simulink Diagram"/><br/>
  <sub><i>Simulink Architecture — Second-Order Nonlinear Integrator Chain</i></sub>
</p>
<p align="center">
  <img src="figures/plots/nonlinear_ode_solvers.png" width="88%" alt="Solver and Tolerance Comparison"/><br/>
  <sub><i>Simulation Result — Multi-Solver (ode45 / ode23 / ode113) Convergence Across Relative Tolerances</i></sub>
</p>

---

### 3. Quarter-Car Passive Suspension — Ride-Comfort Damping Trade-Off

Force-equilibrium second-order suspension model (`ω_n = 8.0 rad/s`, 12-digit closed-form verification) traversing a `10 cm` half-sine speed bump, achieving minimum RMS vertical comfort acceleration (`1.808 m/s²`) at `ζ = 0.707`.

<p align="center">
  <img src="figures/diagrams/quarter_car_suspension.png" width="82%" alt="Quarter-Car Suspension Simulink Diagram"/><br/>
  <sub><i>Simulink Architecture — Force-Equilibrium Base-Excited Quarter-Car Suspension</i></sub>
</p>
<p align="center">
  <img src="figures/plots/quarter_car_speed_bump.png" width="88%" alt="Quarter-Car Speed Bump Response"/><br/>
  <sub><i>Simulation Result — 10 cm Speed-Bump Vertical Displacement and Comfort Acceleration</i></sub>
</p>

---

### 4. Third-Order DC Servo Motor — Filtered PID & Actuator Anti-Windup

Full third-order armature-inductance servo model exposing the Routh–Hurwitz stability limit (`K_p,crit = 4.55`) missed by second-order reduction, paired with disturbance-rejecting filtered PID control and `±12 V` back-calculation anti-windup (`14.63% → 0.00%` saturation overshoot).

<p align="center">
  <img src="figures/diagrams/dc_servo_pid_antiwindup.png" width="88%" alt="DC Servo PID Anti-Windup Simulink Diagram"/><br/>
  <sub><i>Simulink Architecture — Third-Order DC Servo with Filtered PID, Back-Calculation Anti-Windup, and ±12 V Saturation</i></sub>
</p>
<p align="center">
  <img src="figures/plots/dc_servo_pid_antiwindup.png" width="88%" alt="DC Servo PID and Anti-Windup Results"/><br/>
  <sub><i>Simulation Result — Load-Torque Disturbance Rejection, Large-Step Saturation Recovery, and Armature Current Moderation</i></sub>
</p>

---

<details>
<summary><b>Additional Systems: Turbo-Alternator AGC &amp; Buffered Third-Order Active Circuit</b></summary>

#### Turbo-Alternator Frequency Regulation (Supplementary Integral AGC)

Outer supplementary integral feedback eliminates the permanent `-1.1765 mHz` load-step droop inherent to primary proportional control, matching analytical transfer-function evaluation within `6.41 × 10⁻⁹ Hz`.

<p align="center">
  <img src="figures/diagrams/turbo_alternator_agc.png" width="82%" alt="Turbo-Alternator AGC Simulink Diagram"/><br/>
  <sub><i>Simulink Architecture — Governor-Controlled Turbo-Alternator with Supplementary AGC</i></sub>
</p>
<p align="center">
  <img src="figures/plots/turbo_alternator_frequency.png" width="88%" alt="Turbo-Alternator Frequency Responses"/><br/>
  <sub><i>Simulation Result — Reference and Load-Step Frequency Regulation with Pointwise Verification Residuals</i></sub>
</p>

#### Buffered Third-Order Active Electronic Circuit

Two-stage RLC–integrator differential-equation model decoupled by a unity-gain emitter-follower buffer (`H(s) = 8 / (s³ + 3s² + 10s + 8)`), capturing nominal monotonic filtering, undamped oscillation (`R₁ = 0 Ω`), heavy overdamping (`R₁ = 100 Ω`), and inductive resonance (`L = 1.0 H`).

<p align="center">
  <img src="figures/diagrams/third_order_circuit.png" width="86%" alt="Third-Order Active Circuit Simulink Diagram"/><br/>
  <sub><i>Simulink Architecture — Two-Stage Buffered RLC–Integrator Differential-Equation Model</i></sub>
</p>
<p align="center">
  <img src="figures/plots/third_order_circuit_steps.png" width="88%" alt="Third-Order Circuit Parametric Step Responses"/><br/>
  <sub><i>Simulation Result — Parametric Step Responses Across Damping and Inductance Regimes</i></sub>
</p>

</details>

---

## Repository Structure

```text
Simulink-Control-Systems/
├── README.md
├── models/                    # 19 programmatic Simulink (.slx) models
├── scripts/                   # 15 modular MATLAB simulation, linearisation, and plotting scripts
│   ├── run_all.m              # Master runner reproducing all models, figures, and metrics
│   ├── sim01_linear_pi.m … sim08_dc_servo_motor.m
│   └── [plotting & Simulink export utilities]
├── figures/
│   ├── diagrams/              # Representative white-background Simulink block diagrams (400 DPI)
│   └── plots/                 # Corresponding high-resolution MATLAB verification plots (400 DPI)
└── results/
    └── benchmark_metrics.json # Machine-readable quantitative verification dataset
```

## Quick Start

Open **MATLAB R2025b** (with Simulink and Control System Toolbox) in the cloned repository directory and run:

```matlab
run('scripts/run_all.m')
```
