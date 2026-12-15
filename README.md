# Boeing 747-100 Longitudinal Flight Dynamics & Pitch Control System
> **[Open Interactive Technical Report & Live Flight Simulator](https://bishesh-aero.github.io/B747-Longitudinal-Pitch-Control/)**

A complete flight dynamics modeling, optimal/classical controller synthesis, and nonlinear Simulink verification workflow for the Boeing 747-100 across five subsonic and transonic cruise regimes (Mach 0.50–0.90).

**Author:** Bishesh Debnath — Department of Aerospace Engineering, IIEST Shibpur  
**Tools:** MATLAB, Simulink, Control System Toolbox

---

## 1. Aircraft State-Space Model (SI Units)

The linearized longitudinal equations of motion are formulated about steady, wings-level trim (θ<sub>0</sub> = 0 rad) using state vector **x** = [u, w, q, θ]<sup>T</sup> and elevator deflection input δ<sub>e</sub> (positive trailing-edge down):

> **ẋ = Ax + Bδ<sub>e</sub>**

* **Constant Inertial & Trim Parameters:** Mass m = 288,774 kg, pitch inertia I<sub>yy</sub> = 44,878,000 kg·m², gravity g = 9.81 m/s², longitudinal control derivative X<sub>δe</sub> = 0.0 m/(s²·rad).
* **Flight Envelope Evaluated (Nelson & Roskam Published Data):**

| Flight Condition | Altitude (m) | Airspeed u<sub>0</sub> (m/s) | M<sub>w</sub> (1/m·s) | M<sub>q</sub> (1/s) | M<sub>δe</sub> (1/s²·rad) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Nelson Cond 5 (Mach 0.50) | 6,096 | 158.02 | -0.005603 | -0.42107 | -1.1048 |
| Roskam Cruise (Mach 0.65) | 6,096 | 205.13 | -0.006351 | -0.54169 | -1.6937 |
| Nelson Cond 7 (Mach 0.80 Low) | 6,096 | 252.84 | -0.004921 | -0.66721 | -2.0966 |
| **Nelson Cond 9 (Mach 0.80 Nominal)** | **12,192** | **236.06** | **-0.003496** | **-0.33797** | **-1.1586** |
| Nelson Cond 10 (Mach 0.90 Transonic) | 12,192 | 265.57 | -0.006142 | -0.39765 | -1.2135 |

---

## 2. Control Architectures & Design Targets

Both controllers were synthesized at **Nelson Condition 9** to track a +5° pitch step command subject to rise time T<sub>r</sub> < 2 s, overshoot M<sub>p</sub> < 10%, settling time T<sub>s</sub> < 10 s, steady-state error e<sub>ss</sub> < 2%, and peak elevator deflection |δ<sub>e</sub>|<sub>max</sub> ≤ 20°:

1. **2-DOF PID Controller (Output Feedback):** Uses proportional setpoint weighting (b = 0.65) and derivative setpoint weighting (c = 0) with a low-pass derivative filter (N = 20, T<sub>f</sub> = 0.05 s) and gains K<sub>p</sub> = 3.2, K<sub>i</sub> = 1.6, K<sub>d</sub> = 2.6 to suppress step kick.
2. **LQI Controller (Augmented Full-State Feedback):** Augments the plant with integral pitch tracking error ė<sub>I</sub> = θ<sub>ref</sub> − θ (**x**<sub>aug</sub> = [u, w, q, θ, e<sub>I</sub>]<sup>T</sup>) and solves the continuous Algebraic Riccati Equation with Q<sub>aug</sub> = diag(0, 0.01, 8.0, 25.0, 45.0) and R = 0.05.

---

## 3. Simulink Validation & Multi-Condition Robustness

The closed-loop Simulink model (`B747_Pitch_Control.slx`) includes a first-order hydraulic actuator lag (τ = 0.1 s), ±20° mechanical saturation, and a w<sub>g</sub> = 10 m/s vertical wind gust step injected at t = 8 s via ẋ = Ax + Bδ<sub>e</sub> + A(:,2)w<sub>g</sub>.

| Metric (+5° Step + 10 m/s Gust) | 2-DOF PID | LQI (Integral LQR) |
| :--- | :---: | :---: |
| Nominal Overshoot (M<sub>p</sub>) | ~6.4% | ~0.0% |
| Nominal Settling Time (T<sub>s</sub>) | ~9.35 s | ~9.5 s |
| Peak Step Elevator Deflection | ~9.2 deg | ~7.2 deg |
| Peak Gust-Rejection Elevator Effort | ~2.8 deg | ~5.1 deg (immediate K<sub>w</sub> response) |
| Fixed-Gain Envelope Stability (Mach 0.50–0.90) | Stable across all 5 regimes | Stable with near-invariant trajectory |

### Simulation Plots
![Open-Loop Longitudinal Modes](open_loop_modes.png)
![Nominal 2-DOF PID vs LQI Step Response](nominal_pid_vs_lqi.png)
![Simulink Dual-Loop Architecture](simulink_architecture.png)
![Simulink Pitch Gust Response](simulink_pitch_gust.png)
![Simulink Elevator Deflection](simulink_elevator_gust.png)
![Five-Condition Robustness Sweep](robustness_sweep.png)

---

## 4. How to Run
1. Open MATLAB and set the working directory to the repository folder.
2. Run `init_b747` to load Condition 9 state-space matrices into the workspace.
3. Run `pid_design` and `lqr_design` to populate controller gains (`Kp, Ki, Kd, N, b, c, Kx, Ki_lqr`).
4. Open `B747_Pitch_Control.slx` and click **Run** to inspect the dual-loop pitch and elevator Scope traces.
5. Run `robustness_sweep` to reproduce the 5-condition envelope comparison.
