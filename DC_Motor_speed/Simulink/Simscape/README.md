# DC Motor Speed Control — Simscape Physical Model Validation

> **Project:** Control System MATLAB / DC Motor Speed Control  
> **Scope:** `DC_Motor_speed/Simulink/Simscape/`  
> **Status:** Two selected controllers implemented and compared against mathematical Simulink results  
> **Evidence:** Screenshots and MATLAB numerical outputs provided during the actual simulations, December 1, 2026

## 1. Purpose and scope

This folder documents **closed-loop speed control on the component-level Simscape DC motor**. It validates two **previously designed** controllers on the physical-domain model rather than redesigning them:

1. **Frequency Response — Lead–Lag compensator**
2. **PID — original validated controller**

The complete mathematical controller-development history is documented separately under `../Control/`, and the open-loop Simulink/Simscape motor-model construction and transfer-function extraction under `../Modeling/`. Other controller variants (P, PI, Root Locus Lag) are intentionally **not** repeated here.

The screenshots are **actual user-provided model, scope, and MATLAB result captures**. Native `.slx` project files have since been uploaded separately to GitHub; the original modeling and controller files are linked below. This documentation patch does not alter them.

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

## 6. Reproducing the experiments

1. Initialize the motor parameters and both controller designs using [`simscape_controller_parameters.m`](simscape_controller_parameters.m).
2. Open the existing user-built Simscape motor with its correct physical parameter fields.
3. Use speed **W**, not position **A**, for negative feedback; log velocity after **PS-Simulink Converter**.
4. Run the Lead–Lag experiment for **5 s**, log the speed as `speed_simscape_ll`, and calculate both endpoint- and reference-based `stepinfo`.
5. Replace Lead and Lag with the PID Controller block; set `P`, `I`, `D`, `N` to the values above, run for **5 s**, and log `speed_simscape_pid`.
6. Run [`validate_simscape_results.m`](validate_simscape_results.m) in the same MATLAB session, if the output logging names and `out` structure are available.

**Limitations:** These results represent idealized, deterministic linear-model simulations. No voltage saturation, current limits, measurement noise, quantization or hardware-in-the-loop validation is demonstrated. The original `.slx` assets are now published in the repository; nevertheless, independently rerunning them within MATLAB/Simscape was not possible during this documentation-only review.

## 7. Source of evidence and documentation organization

- `/figures/` — seven actual Simscape model, Scope and numerical-results screenshots, including both Lead–Lag `stepinfo` definitions.
- [`simispace/script/DC_Motor_Frequency_lead_Lag.m`](simispace/script/DC_Motor_Frequency_lead_Lag.m) — uploaded Lead–Lag motor/controller initialization script.
- [`simispace/script/DC_Motor_Frequency_PID.m`](simispace/script/DC_Motor_Frequency_PID.m) — uploaded PID motor/controller initialization script.
- [`simscape_controller_parameters.m`](simscape_controller_parameters.m) — optional parameter helper from the original documentation package; **not currently uploaded to GitHub**.
- [`validate_simscape_results.m`](validate_simscape_results.m) — optional helper from the original documentation package; **not currently uploaded to GitHub**. The `.m` scripts already uploaded under `simispace/script/` contain commented validation commands.
- `../Control/` — mathematical Simulink controller implementations and comparisons.
- `../Modeling/` — physical and mathematical motor modeling and linearization.

## Native Simscape source models

- [Lead–Lag physical closed-loop model](simispace/DC_Motor_Simscape_Lead_Lag_Controller.slx)
- [PID physical closed-loop model](simispace/DC_Motor_Simscape_PID_Controller.slx)
- [Lead–Lag MATLAB parameter script](simispace/script/DC_Motor_Frequency_lead_Lag.m)
- [PID MATLAB parameter script](simispace/script/DC_Motor_Frequency_PID.m)

The existing folder name `simispace/` is intentionally retained because these are **the actual repository paths**. Do not rename these folders without updating links and checking MATLAB dependencies. The 7 real Simscape figure assets in `figures/` were included in this update to restore the previously broken image links.
