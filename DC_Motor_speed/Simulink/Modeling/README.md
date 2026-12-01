# DC Motor Speed Control — Simulink & Simscape Modeling

## Overview

This stage validates two implementations of the same armature-controlled DC motor:

- **Simulink mathematical model:** assembled from the coupled electrical and mechanical differential equations using `Sum`, `Gain`, and `Integrator` blocks.
- **Simscape physical model:** assembled from physical electrical and rotational elements, connected to Simulink by signal converters and measurement sensors.

The purpose is **plant modeling and validation**, not controller tuning. Controllers developed through Root Locus, Frequency Response, and P/PI/PID are evaluated separately under `Simulink/Control/`.

## 1. Parameters and governing equations

| Parameter | Value | Meaning |
|---|---:|---|
| `J` | `0.01 kg·m²` | Rotor inertia |
| `b` | `0.1 N·m·s/rad` | Viscous rotational damping |
| `Kt` | `0.01 N·m/A` | Torque constant |
| `Ke` | `0.01 V·s/rad` | Back-EMF constant |
| `R` | `1 Ω` | Armature resistance |
| `L` | `0.5 H` | Armature inductance |

Applied armature voltage is **V(t)**; armature current is **i(t)**; angular velocity is **omega(t) = d(theta)/dt**.

Electrical and mechanical dynamics:

$$
L\frac{di}{dt}=V-Ri-K_e\omega
$$

$$
J\frac{d\omega}{dt}=K_ti-b\omega
$$

Taking Laplace transforms with zero initial conditions, eliminating current and solving for speed divided by voltage gives:

$$
P(s)=\frac{\Omega(s)}{V(s)}
=\frac{K_t}{(Js+b)(Ls+R)+K_tK_e}
$$

Using the listed physical values:

$$
P(s)=\frac{2}{s^2+12s+20.02}
$$

For a **1 V voltage step** the theoretical steady-state speed is:

$$
\omega_{ss}=P(0)\cdot1=\frac{2}{20.02}\approx0.09990\ \text{rad/s}
$$

## 2. Mathematical motor model in Simulink

The upper branch implements the electrical equation: subtract **resistive voltage drop** (`R*i`) and **back EMF** (`Ke*omega`) from applied voltage, multiply by `1/L`, and integrate to obtain current. The lower branch implements the mechanical equation: subtract **viscous damping torque** (`b*omega`) from electromagnetic torque (`Kt*i`), multiply by `1/J`, and integrate to obtain speed.

![DC motor differential-equation implementation inside the Simulink subsystem](figures/01_simulink_internal_equation_model.png)

*Figure 1. User-built DC motor mathematical subsystem: electrical loop, mechanical loop, and electromechanical coupling.*

The motor is encapsulated as a subsystem with one voltage input and one speed output. A unit-voltage Step and Scope provide the initial **open-loop** test.

![Simulink DC motor subsystem and open-loop voltage step](figures/02_simulink_open_loop_subsystem.png)

*Figure 2. Initial open-loop arrangement: applied voltage, motor subsystem, and speed display.*

![Simulink open-loop speed response](figures/03_simulink_open_loop_scope.png)

*Figure 3. Recorded open-loop speed response. The trace approaches approximately 0.1 rad/s as predicted by the analytical plant model.*

## 3. Extract the Simulink linear model into MATLAB

The model was linearized using **Model Linearizer**, selecting the voltage path as the linear-analysis input and motor speed as the output, around the **model initial condition**. MATLAB generated a continuous-time two-state representation.

![State-space matrices from Simulink Model Linearizer](figures/04_simulink_linearization_state_space.png)

*Figure 4. Simulink linearization result in State-Space form.*

The measured state-space matrices in this model are:

$$
A=\begin{bmatrix}-2&-0.02\\1&-10\end{bmatrix},\quad
B=\begin{bmatrix}2\\0\end{bmatrix},\quad
C=\begin{bmatrix}0&1\end{bmatrix},\quad D=0
$$

The input/output transfer function follows from:

$$
P(s)=C(sI-A)^{-1}B+D=\frac{2}{s^2+12s+20.02}
$$

![Transfer function displayed by Model Linearizer](figures/05_simulink_linearization_transfer_function.png)

*Figure 5. Transfer Function result within Model Linearizer.*

The model was also exported to the MATLAB workspace and inspected using:

```matlab
% After exporting the result as linsys1
tf(linsys1)
zpk(linsys1)
```

![MATLAB command window results for extracted transfer function and poles](figures/06_simulink_matlab_tf_zpk.png)

*Figure 6. MATLAB confirms the numerator, denominator, and poles near -2.003 and -9.997.*

This verifies that the block-level mathematical model matches the theoretical transfer function. The state-space variables are internal integrator states; their ordering is specific to the block realization.

## 4. Physical motor model in Simscape

Unlike Simulink's mathematical signal-flow model, Simscape describes a **physical network**: armature inductance, resistance, electromechanical conversion, rotor inertia, and viscous rotational damping. The physical component parameters must be configured to the same values as the mathematical model; simply declaring MATLAB workspace variables does **not** update Simscape blocks unless their parameter fields reference those variables.

![Internals of the custom physical motor subsystem](figures/07_simscape_motor_physical_subsystem.png)

*Figure 7. Custom-built Simscape DC motor physical subsystem: electrical and rotational domains.*

![Simscape motor with voltage source and current-speed-position measurement](figures/08_simscape_full_measurement_model.png)

*Figure 8. Open-loop physical motor test using a controlled voltage source, physical references, solver configuration, current sensor, and rotational motion sensor. Simulink-PS converts the voltage command; PS-Simulink converters return sensor signals.*

![Additional close-up of the physical motor components](figures/09_simscape_physical_model_components.png)

*Figure 9. Detailed component-level construction of the physical DC motor.*

For the **Voltage to Speed** transfer function, linear analysis points were placed on the **Simulink signal** before the Simulink-PS converter and the **speed signal** after the PS-Simulink converter, not on electrical or mechanical conserving connections.

After configuring the component values, the MATLAB linearization output was:

$$
P_{\mathrm{Simscape}}(s)=\frac{10^{-9}s+2}{s^2+12s+20.02}
$$

![Simscape transfer function and zero-pole-gain extraction in MATLAB](figures/10_simscape_linearization_tf_zpk.png)

*Figure 10. Simscape-based linearization results using `tf(linsys1)` and `zpk(linsys1)`.*

The minute `10^-9*s` numerator term corresponds to an extremely distant zero at approximately `-2e9 rad/s`. It is treated as a numerical linearization artifact for **this nominal, low-frequency motor study**; the denominator, finite poles, and DC gain agree with the mathematical model. This does **not** establish equality at arbitrarily high frequencies or under changed physical operating conditions.

## 5. Modeling validation summary

| Check | Mathematical Simulink model | Physical Simscape model |
|---|---|---|
| Motor dynamics | `Sum` / `Gain` / `Integrator` | Physical electrical and rotational components |
| Input and measured output | Voltage → angular speed | Controlled voltage → measured angular speed |
| Denominator | `s^2 + 12s + 20.02` | `s^2 + 12s + 20.02` |
| Numerator | `2` | `1e-9*s + 2` (numerical residual) |
| Dominant finite poles | `-2.003`, `-9.997` | `-2.003`, `-9.997` |
| DC speed gain | Approximately `0.09990 (rad/s)/V` | Approximately `0.09990 (rad/s)/V` |
| Validation | Analytical + extracted TF + step response | Extracted TF after parameter configuration |

**Conclusion:** The user-built mathematical and physical models show agreement in their nominal voltage-to-speed dynamics within the numerical accuracy of the supplied linearization output. The plant modeling stage is complete for the intended control study.


## Source files and reproduction

The native models and MATLAB scripts are available in the repository. Run the parameter script appropriate to the model **before** simulation; these scripts populate the MATLAB workspace, but commented `stepinfo` commands are not automatically executed. The original user-provided `.slx` files are preserved as uploaded.

| Asset | Repository location |
|---|---|
| Mathematical Simulink plant | [`modoling/DC_Motor_Simulink_Model.slx`](modoling/DC_Motor_Simulink_Model.slx) |
| Physical Simscape plant | [`modoling/DC_Motor_Simscape_Model.slx`](modoling/DC_Motor_Simscape_Model.slx) |

**Folder-name note:** `modoling/` is the actual uploaded path, retained to avoid breaking any links. A later separate rename can use `models/` once references are migrated. These assets have not been executed or checked inside MATLAB as part of this documentation update.

## Next: closed-loop controller tests

The next stage is documented under **`../Control/`**. It uses the **same mathematical motor subsystem** to implement and validate the previously designed Root Locus controllers (P-only and analytical Lag), then Frequency Response controllers (P, Lag, and Lead–Lag), followed by the separate P / PI / PID study. Simscape-based **closed-loop** tests are a separate subsequent stage under `../Simscape/`.
