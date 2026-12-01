# DC Motor Speed Control — Simscape Closed-Loop Validation

**Project:** [Control_System_MatLab](../../../) → [DC Motor Speed Control](../../)  
**Scope:** Physical-domain DC motor control with **Lead–Lag** and **filtered PID**  
**Evidence:** User-recorded Simscape models, Scope traces and MATLAB measurements (December 1, 2026)  
**Source status:** Native `.slx` models and `.m` parameter scripts are linked below. MATLAB/Simscape execution from a clean checkout has **not** been independently verified.

## Original simulation screenshots — direct evidence

Every image below is the **unaltered screenshot supplied during the actual MATLAB/Simscape experiments**. Image bytes are unchanged; only the repository file names are descriptive. The full-resolution original files are embedded in this README using relative paths, so they display on GitHub after the `figures/` directory is uploaded.

### Lead–Lag physical controller

**Actual Simscape wiring:**

![User's original Lead-Lag physical Simscape model](figures/lead_lag_physical_model.webp)

**Actual simulation Scope:**

![User's original Lead-Lag Scope screenshot](figures/lead_lag_scope.webp)

**Original MATLAB measurement (`stepinfo(y,t,1)`):**

![User's original initial Lead-Lag MATLAB measurements](figures/lead_lag_initial_measurement.webp)

**Original MATLAB comparison measurement (`stepinfo(y,t,y(end))`) and reference error:**

![User's original final Lead-Lag MATLAB results, including error](figures/lead_lag_final_measurement.webp)

### PID physical controller

**Actual Simscape wiring:**

![User's original PID physical Simscape model](figures/pid_physical_model.webp)

**Actual simulation Scope:**

![User's original PID Scope screenshot](figures/pid_scope.webp)

**Original MATLAB measurement, including tracking error:**

![User's original PID MATLAB results](figures/pid_measured_results.webp)

### Measured results — original MATLAB evidence

| Measured metric | Lead–Lag Simscape | PID Simscape |
|---|---:|---:|
| Rise time | 0.1537 s | 0.0955 s |
| Settling time (2% endpoint-based) | 1.8084 s | 0.7335 s |
| Overshoot | 1.0928% | 3.5736% |
| Peak time | 0.2704 s | 0.4609 s |
| Peak speed | 1.0043 rad/s | 1.0359 rad/s |
| Measured error at 5 s | 0.6561% | 0.0122% |

The values above are taken from the screenshots, not recalculated or fabricated. End-of-run error is **not** the asymptotic theoretical steady-state error. For Lead–Lag, `stepinfo(y,t,1)` previously gave a 2.2439 s settling time, versus 1.8084 s when `y(end)` was used; this changes the measurement reference, not the system.

---

## Quick start — run the actual uploaded models

| Test | Native Simscape model | Initialization script | Recorded duration |
|---|---|---|---|
| Lead–Lag | [DC_Motor_Simscape_Lead_Lag_Controller.slx](simispace/DC_Motor_Simscape_Lead_Lag_Controller.slx) | [DC_Motor_Frequency_lead_Lag.m](simispace/script/DC_Motor_Frequency_lead_Lag.m) | 5 s |
| Filtered PID | [DC_Motor_Simscape_PID_Controller.slx](simispace/DC_Motor_Simscape_PID_Controller.slx) | [DC_Motor_Frequency_PID.m](simispace/script/DC_Motor_Frequency_PID.m) | 5 s |

1. Open MATLAB with **Simulink and Simscape** available, then set the current folder to `DC_Motor_speed/Simulink/Simscape/simispace/` (or add the relevant folders to your MATLAB path).
2. Run the corresponding `.m` script **before opening/running the model** so the motor and controller workspace variables exist.
3. Open the `.slx` file, verify the physical-component parameters and speed-feedback line, and run the simulation with the stated stop time.
4. The speed output for validation must come from the **W (angular velocity)** port of the rotational motion sensor, after its **PS-Simulink Converter**. Log to a `To Workspace` block as a **timeseries**. The documented variable names are `speed_simscape_ll` and `speed_simscape_pid` respectively. If `Single simulation output` is enabled, access them as `out.speed_simscape_ll` and `out.speed_simscape_pid`.
5. Run the following measurement snippet, changing `signalName` to match the test:

```matlab
signalName = 'speed_simscape_ll'; % or 'speed_simscape_pid'
data = out.(signalName);
t = data.Time;
y = data.Data;
info_endpoint = stepinfo(y, t, y(end));
error_at_end_pct = abs(1 - y(end)) * 100;
disp(info_endpoint)
fprintf('Tracking error at %.2f s: %.4f%%\n', t(end), error_at_end_pct);
```

> **Measurement convention:** For side-by-side comparison with the original recorded runs, transient metrics use `stepinfo(y,t,y(end))`. This uses the **last recorded sample**, not the theoretical steady-state speed. To assess settling against a physical target, specify an appropriate independently established final value and use identical conventions and time resolution in both models. The tracking error above is **finite-time** error, not automatically `e_ss`.

## Contents

- [Physical motor and signal chain](#1-physical-plant-and-mathematical-reference)
- [Lead–Lag validation](#3-frequency-response--leadlag-implementation)
- [PID validation](#4-pid--original-approved-controller)
- [Engineering comparison and limitations](#5-acceptance-summary)
- [Files and screenshots](#7-source-of-evidence-and-documentation-organization)

---

## Simulation evidence — actual model screenshots and MATLAB results

The following figures come from the completed **physical Simscape simulations**. They are part of this repository only when the accompanying `figures/` files have been uploaded alongside this README. Click any image to view it at full resolution.

### Frequency Response: Lead–Lag

[![Lead–Lag connected Simscape controller and motor](figures/lead_lag_physical_model.webp)](figures/lead_lag_physical_model.webp)

*Physical model with speed feedback, cascaded Lead–Lag controller, and the controlled voltage source.*

[![Lead–Lag measured scope traces](figures/lead_lag_scope.webp)](figures/lead_lag_scope.webp)

*Actual three-channel scope (current, angular speed, angular position); the response metrics below are calculated from the speed signal alone.*

[![Final Lead–Lag MATLAB measurement](figures/lead_lag_final_measurement.webp)](figures/lead_lag_final_measurement.webp)

*Validated comparison result, evaluated using `stepinfo(y,t,y(end))`.*

| Recorded Lead–Lag metric | Mathematical Simulink | Physical Simscape |
|---|---:|---:|
| Rise time | 0.1552 s | **0.1537 s** |
| 2% settling time (endpoint-based) | 1.8089 s | **1.8084 s** |
| Overshoot (endpoint-based) | 0.9990% | **1.0928%** |
| Peak speed | 1.0034 rad/s | **1.0043 rad/s** |
| Reference tracking error **at 5 s** | 0.6561% | **0.6561%** |

### Original PID

[![PID connected physical Simscape model](figures/pid_physical_model.webp)](figures/pid_physical_model.webp)

*Physical motor with the original filtered PID and negative angular-speed feedback.*

[![PID scope results](figures/pid_scope.webp)](figures/pid_scope.webp)

[![PID MATLAB validation output](figures/pid_measured_results.webp)](figures/pid_measured_results.webp)

| Recorded PID metric | Mathematical Simulink | Physical Simscape |
|---|---:|---:|
| Rise time | 0.0959 s | **0.0955 s** |
| 2% settling time | 0.7349 s | **0.7335 s** |
| Overshoot | 3.5703% | **3.5736%** |
| Peak speed | 1.0357 rad/s | **1.0359 rad/s** |
| Reference error at end of run | 0.0087% **at 3 s** | **0.0122% at 5 s** |

**Measurement caution:** The Lead–Lag settling-time comparison uses the **last logged sample** (`y(end)`) as the `stepinfo` target, rather than the true theoretical final speed. The **0.6561%** is the measured tracking error **at 5 s**, not the asymptotic steady-state error (approximately 0.5%). The different PID error durations cannot be compared directly. The verified PID gains are P=102.49, I=312.5, D=10.5, and filter N=100.

---

## 1. Purpose and scope

This folder documents **closed-loop speed control on the component-level Simscape DC motor**. It validates two **previously designed** controllers on the physical-domain model rather than redesigning them:

1. **Frequency Response — Lead–Lag compensator**
2. **PID — original validated controller**

The complete mathematical controller-development history is documented separately under `../Control/`, and the open-loop Simulink/Simscape motor-model construction and transfer-function extraction under `../Modeling/`. Other controller variants (P, PI, Root Locus Lag) are intentionally **not** repeated here.

The figures are **actual user-provided model, Scope and MATLAB result screenshots**, not generated substitute measurements. The native `.slx` and `.m` files linked in the Quick Start were uploaded separately; this documentation update does not modify their contents.

## 2. Physical plant and mathematical reference

The component-level motor contains an **Inductor**, **Resistor**, **Rotational Electromechanical Converter**, **Inertia**, and **Rotational Damper**, with physical electrical/mechanical references and a Solver Configuration block. A **Controlled Voltage Source** supplies the armature; a current sensor and rotational motion sensor report current, angular velocity, and angle.

| Parameter | Symbol | Value | Unit |
|:--|:--:|--:|:--|
| Armature resistance | R | 1 | Ω |
| Armature inductance | L | 0.5 | H |
| Rotor inertia | J | 0.01 | kg·m² |
| Viscous damping | b | 0.1 | N·m·s/rad |
| Torque constant | Kt | 0.01 | N·m/A |
| Back-EMF constant | Ke | 0.01 | V·s/rad |

The mathematical model is

$$
L\frac{di}{dt} = V-Ri-K_e\omega,
\qquad
J\frac{d\omega}{dt}=K_ti-b\omega.
$$

Consequently, the voltage-to-speed plant is

$$
P(s)=\frac{\Omega(s)}{V(s)}
=\frac{K_t}{(Js+b)(Ls+R)+K_tK_e}
=\boxed{\frac{2}{s^2+12s+20.02}}.
$$

Prior model-linearization evidence yielded the Simscape numerator approximately `1e-9*s + 2` with the same denominator; the tiny additional coefficient is a numerical artifact at the displayed precision. The reported finite poles are about `-2.003` and `-9.997`.

### Closed-loop signal chain

```text
Speed reference, r(t) = 1 rad/s
       |
       v
  Sum (+ / -) <------------------- PS-Simulink Converter <--- Speed W sensor
       |
       v
   Controller
       |
       v
 Simulink-PS Converter
       |
       v
 Controlled Voltage Source --> Simscape Motor --> Motion Sensor
                                                        |-- Speed W -> feedback / logging
                                                        |-- Position A -> Scope
 Current Sensor ----------------------------------------- Current -> Scope
```

**Critical distinction:** the feedback signal is angular velocity **W** (`rad/s`), **not** angular position **A** (`rad`). The controller output is voltage, while its setpoint is speed. The Mux combines **Current (A)**, **Speed (rad/s)** and **Position (rad)** for viewing only; the different physical units share a display axis, so the speed trace must be logged separately for performance calculations.

## 3. Frequency Response — Lead–Lag implementation

The controller is the pre-existing frequency-domain design, used **unchanged**:

$$
\boxed{C_{LL}(s)=56.42824\,
\frac{s+0.9006}{s+0.025512}\,
\frac{1+0.127268s}{1+0.078575s}}.
$$

Its design reference was a 10 rad/s crossover and a target phase margin of 65°. Two cascaded Transfer Fcn blocks were implemented in the actual physical model:

| Block | Numerator coefficient vector | Denominator coefficient vector |
|:--|:--|:--|
| Lead | `[0.127268 1]` | `[0.078575 1]` |
| Lag | `56.42824 * [1 0.9006]` | `[1 0.025512]` |

![Lead–Lag physical-domain closed loop](figures/lead_lag_physical_model.webp)

*Actual Simscape model: negative velocity feedback, Lead and Lag blocks in series, controlled voltage source and physically modeled DC motor.*

![Lead–Lag scope](figures/lead_lag_scope.webp)

*Actual three-channel Scope: current, velocity, and position. Speed must be interpreted on its own scale.*

### 3.1 Recorded results

The user ran a **5 s** simulation. The first MATLAB measurement used `stepinfo(y,t,1)` with the **reference value** as the specified final value; the second used `stepinfo(y,t,y(end))` with the **last recorded sample**. These are different metrics definitions; the physical response was not changed between calculations.

| Metric | `stepinfo(y,t,1)` | `stepinfo(y,t,y(end))` — comparison basis |
|:--|--:|--:|
| Rise time (s) | 0.1553 | **0.1537** |
| Settling time, 2% (s) | 2.2439 | **1.8084** |
| Overshoot (%) | 0.4295 | **1.0928** |
| Peak speed (rad/s) | 1.0043 | **1.0043** |
| Peak time (s) | 0.2704 | **0.2704** |
| Last logged speed (rad/s), 5 s | 0.9934 | **0.9934** |
| Absolute reference error at 5 s (%) | 0.6561 | **0.6561** |

![Initial Lead–Lag measurement](figures/lead_lag_initial_measurement.webp)

![Final Lead–Lag measurement — chosen comparison basis](figures/lead_lag_final_measurement.webp)

**Important interpretation:** `y(end)` is the **last sample**, not necessarily the infinite-time final value. The 2% settling band for `1` is `[0.98, 1.02]`; for `0.9934` it is approximately `[0.9735, 1.0133]`. The different boundaries explain the substantial shift in reported settling time. The theoretical steady-state speed is near `0.995 rad/s` (approximately 0.5% tracking error), while **0.6561%** is the measured error **at t = 5 s**. No controller parameters or model connections were changed to produce this difference.

### 3.2 Simulink vs Simscape — Lead–Lag

Both compared step-response rows below use the **sampled endpoint** as the `stepinfo` final-value argument, as in the user's reported simulations.

| Metric | Mathematical Simulink | Physical Simscape |
|:--|--:|--:|
| Rise time (s) | 0.1552 | 0.1537 |
| Settling time, 2% (s) | 1.8089 | 1.8084 |
| Overshoot (%) | 0.9990 | 1.0928 |
| Peak time (s) | 0.2813 | 0.2704 |
| Peak speed (rad/s) | 1.0034 | 1.0043 |
| Last recorded speed, 5 s (rad/s) | 0.993439 | 0.9934 |
| Measured reference error at 5 s (%) | 0.6561 | 0.6561 |

**Finding:** excellent agreement is observed when the same definition is used, particularly in rise time, settling time and logged speed. Under the **endpoint-based** 2% settling definition, this controller satisfies `Ts < 2 s`; its overshoot is under 5%, and the measured 5 s tracking error is under 1%. For a strict design-acceptance claim against the theoretical steady-state value, rerun both models using a common analytical final speed, identical time sampling and solver settings.

## 4. PID — original approved controller

The previously validated PID settings were retained (the trial PID Tuner candidate that exceeded the overshoot requirement was **not** adopted):

| Parameter | Value |
|:--|--:|
| Proportional gain, `Kp_PID` | **102.49** |
| Integral gain, `Ki_PID` | **312.5** |
| Derivative gain, `Kd_PID` | **10.5** |
| Derivative-filter coefficient, `N_PID` | **100** |
| Controller configuration | Continuous-time, Parallel, PID (filtered derivative) |

The implemented controller is

$$
\boxed{C_{PIDF}(s)=102.49+\frac{312.5}{s}+10.5\,\frac{100s}{s+100}}.
$$

The Lead and Lag blocks were replaced by a single **PID Controller** block; the physical motor, voltage source, velocity feedback and sensor connections remained the same.

![PID physical-domain closed loop](figures/pid_physical_model.webp)

![PID scope](figures/pid_scope.webp)

### 4.1 Recorded Simscape PID results

The supplied MATLAB output reported the following from the actual simulation:

| Metric | Simscape PID |
|:--|--:|
| Rise time | **0.0955 s** |
| Settling time, 2% | **0.7335 s** |
| Overshoot | **3.5736%** |
| Peak speed | **1.0359 rad/s** |
| Peak time | **0.4609 s** |
| Last sampled speed | **1.0001 rad/s** (display rounded) |
| Measured reference error at 5 s | **0.0122%** |

![PID measured performance](figures/pid_measured_results.webp)

The displayed final speed is rounded; for comparison and error reporting, the MATLAB-reported error is retained at its higher precision. The integrator gives zero **theoretical** step tracking error for the stable linear, unsaturated loop; `0.0122%` is a finite-horizon logged value.

### 4.2 Simulink vs Simscape — PID

| Metric | Mathematical Simulink | Physical Simscape |
|:--|--:|--:|
| Rise time (s) | 0.0959 | **0.0955** |
| Settling time, 2% (s) | 0.7349 | **0.7335** |
| Overshoot (%) | 3.5703 | **3.5736** |
| Peak time (s) | 0.4747 | **0.4609** |
| Peak speed (rad/s) | 1.0357 | **1.0359** |
| Measured reference error | 0.0087% **at 3 s** | 0.0122% **at 5 s** |

The PID responses agree closely in all reported transient measurements. The final-error values should **not** be compared as a controlled experiment without matching the simulation duration (3 s vs 5 s), solver/sample times, and error-computation method. Both are below the 1% requirement at their respective measurement times.

## 5. Acceptance summary

The original design requirements were:

$$
T_s<2\ \mathrm{s},\qquad M_p<5\%,\qquad e_{ss}<1\%.
$$

| Test | Lead–Lag in physical Simscape | PID in physical Simscape |
|:--|:--|:--|
| Rise time | 0.1537 s | **0.0955 s** |
| Settling time | 1.8084 s **with endpoint-based `stepinfo`** | **0.7335 s** |
| Overshoot | **1.0928%** (endpoint-based) | 3.5736% |
| Error at t=5 s | 0.6561% | **0.0122%** |
| Assessment | Meets targets under the explicitly stated comparison method; check strict final-value settling separately | Meets all reported targets |

**Engineering interpretation:** The lead–lag solution had less measured overshoot; the PID solution was faster and had lower finite-horizon tracking error. Both physical-domain implementations reproduced the behavior of their mathematical Simulink counterparts closely, provided the metrics are compared consistently.

## 6. Reproducibility checklist and technical boundaries

- Both controllers are tested in **unity negative speed feedback**; the speed setpoint is **1 rad/s** and controller output drives the **controlled voltage source**.
- The physical network uses identical nominal motor constants for both tests; no component values or motor topology were intentionally changed between Lead–Lag and PID.
- The reference simulation evidence was collected in MATLAB with a 5-second horizon. Exact release, solver configuration, and sampling density are **not documented**, so tiny differences on a fresh run are possible.
- **Recorded 5-second error** is distinguished from asymptotic steady-state error. For Lead–Lag, the theoretical error is approximately **0.5%**; for stable, ideal unsaturated PID with integral action it is **0%**.
- The PID Tuner preview that predicted **5.73% overshoot** was **not adopted**. The published PID model uses the **original accepted parameters**.
- These experiments do not demonstrate voltage saturation, current limiting, sensor noise, hardware validation, or robustness to parameter variation. Therefore they are **model-level evidence**, not proof of real motor performance.
- The uploaded parameter scripts initialize variables; portions of the measurement commands in the existing scripts are commented. The Quick Start snippet above can be run after simulation to reproduce the calculations.

## 7. Source of evidence and documentation organization

**Original executable files** (paths match the *existing* repository; original spelling is preserved to avoid broken links):

| File | Purpose |
|---|---|
| [simispace/DC_Motor_Simscape_Lead_Lag_Controller.slx](simispace/DC_Motor_Simscape_Lead_Lag_Controller.slx) | Physical motor plus Lead–Lag speed controller |
| [simispace/DC_Motor_Simscape_PID_Controller.slx](simispace/DC_Motor_Simscape_PID_Controller.slx) | Physical motor plus filtered PID speed controller |
| [simispace/script/DC_Motor_Frequency_lead_Lag.m](simispace/script/DC_Motor_Frequency_lead_Lag.m) | DC motor and Lead–Lag controller variables |
| [simispace/script/DC_Motor_Frequency_PID.m](simispace/script/DC_Motor_Frequency_PID.m) | DC motor and PID parameters |

**Images:** Seven original screenshots are included inside [`figures/`](figures/): Lead–Lag model, Scope, initial and final MATLAB measurements; PID model, Scope, and measured results. All relative image links in this README point to these files.

**Related sections:** [Mathematical and physical modeling](../Modeling/) · [Simulink controller results](../Control/) · [Analytical controller design](../../Control/)

> The directory name `simispace/` is a pre-existing typo in the uploaded project and is intentionally retained in links. Any future rename must update all README paths and check MATLAB model references first.
