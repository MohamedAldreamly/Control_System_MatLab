# DC Motor Speed Control — Simscape Validation

**Project:** [Control_System_MatLab](../../../) / [DC_Motor_speed](../../)  
**Scope:** Physical-domain closed-loop speed control using the previously designed **Frequency Response Lead–Lag** and **filtered PID** controllers.  
**Evidence:** Original MATLAB/Simulink/Simscape screenshots and numerical outputs recorded on December 1, 2026.

## Overview

This section evaluates two selected controllers on the **component-level Simscape DC motor**, and compares measured speed responses with the mathematical Simulink implementation. Controller design derivations are documented in [Simulink Control](../Control/) and the [analytical Control section](../../Control/); physical and mathematical plant construction is in [Modeling](../Modeling/).

The system uses a **1 rad/s speed reference**, unity **negative angular-velocity feedback**, and a controller-generated **armature voltage** command. The feedback signal must come from the rotational motion sensor's **W (rad/s)** port, after its PS-Simulink Converter—not the **A (rad)** position port.

### Physical plant

| Parameter | Symbol | Value | Unit |
|---|---|---:|---|
| Armature resistance | `R` | 1 | Ω |
| Armature inductance | `L` | 0.5 | H |
| Rotor inertia | `J` | 0.01 | kg·m² |
| Viscous friction | `b` | 0.1 | N·m·s/rad |
| Torque constant | `Kt` | 0.01 | N·m/A |
| Back-EMF constant | `Ke` | 0.01 | V·s/rad |

The electromechanical equations are

$$L\frac{di}{dt}=V-Ri-K_e\omega,\qquad J\frac{d\omega}{dt}=K_ti-b\omega.$$

Their voltage-to-speed transfer function is

$$P(s)=\frac{\Omega(s)}{V(s)}=\frac{K_t}{(Js+b)(Ls+R)+K_tK_e}=\boxed{\frac{2}{s^2+12s+20.02}}.$$

The model uses a resistor, inductor, rotational electromechanical converter, inertia, rotational damper, controlled voltage source, current sensor, rotational motion sensor, references, and Solver Configuration. Its previously extracted transfer function matched the mathematical model to numerical precision (a residual $10^{-9}s$ numerator term was reported).

## 1. Frequency Response — Lead–Lag controller

The frequency-domain design is preserved unchanged:

$$\boxed{C_{LL}(s)=56.42824\,\frac{s+0.9006}{s+0.025512}\,\frac{1+0.127268s}{1+0.078575s}}.$$

The nominal design targets were gain crossover **10 rad/s** and phase margin **65°**. In Simscape, two `Transfer Fcn` blocks are connected in series, before the `Simulink-PS Converter` and controlled voltage source.

| Block | Numerator | Denominator |
|---|---|---|
| Lead | `[0.127268 1]` | `[0.078575 1]` |
| Lag | `56.42824 * [1 0.9006]` | `[1 0.025512]` |

**Original Simscape model**

![Actual Simscape Lead–Lag control diagram](figures/lead_lag_physical_model.webp)

**Original scope — current, speed, and position**

![Actual Lead–Lag scope](figures/lead_lag_scope.webp)

The scope traces have *different physical units* on one display. Performance measurements were computed from the **speed timeseries only**.

### Measurement method — why two MATLAB readouts differ

The simulation was run for **5 s**. The first evaluation used a specified final response value of `1`; the comparison evaluation used the **last sampled speed** `y(end)`:

| Simscape measurement | `stepinfo(y,t,1)` | `stepinfo(y,t,y(end))` |
|---|---:|---:|
| Rise time (s) | 0.1553 | **0.1537** |
| Settling time, 2% (s) | 2.2439 | **1.8084** |
| Overshoot (%) | 0.4295 | **1.0928** |
| Peak time (s) | 0.2704 | 0.2704 |
| Peak speed (rad/s) | 1.0043 | 1.0043 |
| Speed at 5 s (rad/s) | 0.9934 (rounded) | 0.9934 (rounded) |
| Reference error at 5 s | 0.6561% | 0.6561% |

**Original MATLAB measurement with final-value argument `1`**

![Original Lead–Lag first MATLAB results](figures/lead_lag_initial_measurement.webp)

**Original MATLAB measurement with `y(end)` and error calculation**

![Original Lead–Lag comparison results including error](figures/lead_lag_final_measurement.webp)

**Important:** These two rows of measurements describe **the same physical simulation**. Changing the final-value argument changes the 2% settling band; it does **not** alter the controller, motor, or response. The last sample (`≈0.9934 rad/s`) is **not necessarily the true asymptotic speed** (`≈0.995 rad/s` predicted). Thus `0.6561%` is the error **measured at 5 s**, not the theoretical steady-state error (approximately `0.5%`).

### Comparison with mathematical Simulink

Both sets of transient metrics below use the **last-sample convention** reported during the experiments.

| Metric | Simulink | Simscape |
|---|---:|---:|
| Rise time | 0.1552 s | **0.1537 s** |
| Settling time (2%) | 1.8089 s | **1.8084 s** |
| Overshoot | 0.9990% | **1.0928%** |
| Peak time | 0.2813 s | 0.2704 s |
| Peak speed | 1.0034 rad/s | 1.0043 rad/s |
| Speed at 5 s | 0.993439 rad/s | ≈0.9934 rad/s |
| Error at 5 s | 0.6561% | **0.6561%** |

The reported responses agree closely under the same measurement convention. The endpoint-based settling time is below 2 s, but a strict acceptance calculation should consistently use the *true steady-state final value* for both models.

## 2. Filtered PID controller

The original validated PID—not the unaccepted PID Tuner preview—was implemented with a `PID Controller` block in **continuous-time, parallel form**:

| Gain | Value |
|---|---:|
| `Kp_PID` | **102.49** |
| `Ki_PID` | **312.5** |
| `Kd_PID` | **10.5** |
| Derivative filter `N_PID` | **100** |

$$\boxed{C_{PIDF}(s)=102.49+\frac{312.5}{s}+10.5\frac{100s}{s+100}}.$$

The physical motor, sensors, voltage source, and speed feedback were preserved; the Lead and Lag blocks were replaced with the PID block.

**Original Simscape PID model**

![Actual Simscape PID control diagram](figures/pid_physical_model.webp)

**Original PID scope — current, speed, and position**

![Actual PID scope](figures/pid_scope.webp)

**Original MATLAB performance and tracking-error output**

![Actual PID MATLAB measurements](figures/pid_measured_results.webp)

### Comparison with mathematical Simulink

| Metric | Simulink | Simscape |
|---|---:|---:|
| Rise time | 0.0959 s | **0.0955 s** |
| Settling time (2%) | 0.7349 s | **0.7335 s** |
| Overshoot | 3.5703% | **3.5736%** |
| Peak time | 0.4747 s | 0.4609 s |
| Peak speed | 1.0357 rad/s | 1.0359 rad/s |
| Final recorded speed | ≈1.0001 rad/s | ≈1.0001 rad/s |
| Reference error at recorded endpoint | 0.0087% **at 3 s** | **0.0122% at 5 s** |

The measured transients are nearly identical. **Do not directly compare the endpoint errors** as an identical-duration test: Simulink was evaluated at **3 s** and Simscape at **5 s**. For the stable, unsaturated linear loop, integral action gives a theoretical zero steady-state error to a step.

## 3. Engineering conclusions

Original design requirements: **2% settling time < 2 s**, **overshoot < 5%**, and **steady-state speed tracking error < 1%**.

- **Lead–Lag:** low measured overshoot and finite-time error below 1%; endpoint-based settling time **1.8084 s**. Its strict 2% settling-time result against the asymptotic final value remains to be evaluated with a common reference and sampling convention.
- **Filtered PID:** faster response (**0.7335 s** settling time) at the expense of greater, but still acceptable, overshoot (**3.5736%**). Its measured 5 s error is **0.0122%**.
- **Model agreement:** Simulink and Simscape results support close nominal agreement for both controllers. They do not constitute hardware validation or tests of saturation, noise, disturbances, or parameter sensitivity.

The separate PID Tuner candidate predicting **5.73% overshoot** was **not accepted** and is not the configuration represented by this Simscape PID model.

## 4. Run the uploaded models

| Experiment | Executable `.slx` model | MATLAB initialization script |
|---|---|---|
| Lead–Lag | [`DC_Motor_Simscape_Lead_Lag_Controller.slx`](simispace/DC_Motor_Simscape_Lead_Lag_Controller.slx) | [`DC_Motor_Frequency_lead_Lag.m`](simispace/script/DC_Motor_Frequency_lead_Lag.m) |
| PID | [`DC_Motor_Simscape_PID_Controller.slx`](simispace/DC_Motor_Simscape_PID_Controller.slx) | [`DC_Motor_Frequency_PID.m`](simispace/script/DC_Motor_Frequency_PID.m) |

1. Open MATLAB with **Simulink**, **Simscape**, and relevant control tools available. Set the working directory or MATLAB path to include the model and script locations.
2. Run the relevant initialization script, then open its `.slx` model. Check parameters, feedback from sensor port **W**, and **5 s** stop time for the referenced Simscape experiments.
3. Run the model. Log the speed output via a `To Workspace` block configured as `Timeseries` (e.g., `speed_simscape_ll` or `speed_simscape_pid`). If the model uses single simulation output, obtain it from `out`.
4. Extract performance with this MATLAB snippet, replacing the signal name as needed:

```matlab
signalName = 'speed_simscape_ll';  % or 'speed_simscape_pid'
data = out.(signalName);
t = data.Time;
y = data.Data;

info_endpoint = stepinfo(y, t, y(end));
error_at_end_pct = abs(1-y(end)) * 100;

disp(info_endpoint)
fprintf('Tracking error at %.2f s = %.4f%%\n', t(end), error_at_end_pct);
```

`stepinfo(y,t,y(end))` reproduces the **documented endpoint-based comparison**, while `stepinfo(y,t,dcgain(T))` would use a true final value if a validated closed-loop model `T` is available. Prefer the same reference value, simulation horizon, and sampling for strict cross-model comparison. Some supplied `.m` scripts contain commented-out measurement lines, so the snippet above is provided separately.

## Reproducibility notes

- The `simispace/` directory name is preserved exactly as currently published on GitHub; renaming it requires updating links and potentially model references.
- MATLAB release, solver settings, and sample density were not fully recorded; these can cause small numerical differences on a fresh run.
- The screenshots are the **original user-supplied evidence**, each displayed **once** in this README. All seven files are in [`figures/`](figures/).
- The original `.slx` and `.m` files are available in this repository, but a clean-checkout execution has **not** been independently verified.

