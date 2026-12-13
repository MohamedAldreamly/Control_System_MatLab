# DC Motor Speed Control — State-Space Design and Observer

**MATLAB / Simulink | Control Systems | State Feedback | Integral Action | State Observer**

A model-based control project that develops and evaluates a DC motor speed-control system using state-space methods. The workflow starts with an open-loop motor model, proceeds through pole-placement state feedback and integral tracking control, and develops a full-order state observer for estimating motor states from speed measurements.

The MATLAB scripts and hand-built Simulink models are intended to make each equation visible and testable rather than treating the plant or observer as a black box.

> **Project status:** Open-loop modeling, mathematical pole-placement checks, integral-feedback simulation, and a standalone observer-estimation comparison have been demonstrated during development. Combining the observer with the *integral* controller as one final observer-based tracking system remains a separate validation step. The `.slx` models should be added to this folder and checked before claiming a fully reproducible Simulink release.

## 1. Objectives and Design Specifications

For a **1 rad/s target speed**, the control design aims to meet:

| Metric | Requirement |
| --- | ---: |
| 2% settling time | < 2 s |
| Maximum overshoot | < 5% |
| Steady-state speed tracking error | < 1% |
| Closed-loop stability | All poles in the open left half-plane |

The original plant is driven by **armature voltage**. An open-loop step of **1 V** should not be confused with a closed-loop command of **1 rad/s**. The open-loop difference from the speed target is a design-gap comparison, not the error of a speed-tracking controller.

## 2. DC Motor Mathematical Model

The governing electromechanical equations are

\[
L\frac{di}{dt} = V-Ri-K_e\omega
\]

\[
J\frac{d\omega}{dt} = K_ti-b\omega
\]

where \(i\) is armature current, \(\omega\) is angular speed, and \(V\) is the applied armature voltage.

### Physical parameters

| Parameter | Symbol | Value | Units |
| --- | --- | ---: | --- |
| Rotor inertia | \(J\) | 0.01 | kg·m² |
| Viscous friction coefficient | \(b\) | 0.1 | N·m·s/rad |
| Torque constant | \(K_t\) | 0.01 | N·m/A |
| Back-EMF constant | \(K_e\) | 0.01 | V·s/rad |
| Armature resistance | \(R\) | 1 | Ω |
| Armature inductance | \(L\) | 0.5 | H |

Using \(x=[i\ \ \omega]^T\), \(u=V\), and \(y=\omega\):

\[
\dot{x}=Ax+Bu,\qquad y=Cx+Du
\]

\[
A=\begin{bmatrix}-2&-0.02\\1&-10\end{bmatrix},\quad
B=\begin{bmatrix}2\\0\end{bmatrix},\quad
C=\begin{bmatrix}0&1\end{bmatrix},\quad D=0
\]

The equivalent voltage-to-speed transfer function is

\[
G(s)=\frac{\Omega(s)}{V(s)}=\frac{2}{s^2+12s+20.02}.
\]

For a 1 V open-loop step, the expected asymptotic speed is \(G(0)\approx0.0999001\) rad/s.

## 3. Engineering Workflow

### Stage A — Open-loop model and state-space validation

- Build the state equations from electrical and mechanical dynamics.
- Implement the matrices using gains, a summing junction, and an integrator in Simulink.
- Compare the mathematical transfer function with the state-space representation.
- Examine final speed, transient response, and stability.

**Development observation:** the Simulink open-loop response reached approximately **0.0999 rad/s** for the 1 V input; a recorded settling time was approximately **3.0748 s**, with **0% overshoot**. An earlier numerical comparison required aligning the input step time and accounting for nonuniform Simulink solver sample times.

### Stage B — State feedback without integral action

The feedback control law is

\[
u=r-Kx.
\]

The target second-order polynomial is

\[
s^2+5.6s+16,
\]

with desired poles

\[
p_{1,2}=-2.8\pm j2.8566.
\]

The gain is derived through a controllability/canonical-coordinate transformation:

\[
M_c=[B\ AB],\quad T_c=M_cM,\quad K=K_{\mathrm{canonical}}T_c^{-1}
\]

where \(M=\begin{bmatrix}1&12\\0&1\end{bmatrix}\).

The resulting gain is

\[
\boxed{K=[-3.2\ \ 29.99]}.
\]

**Development observation:** the no-integrator feedback simulation produced a settling time of approximately **1.4947 s** and **4.5988% overshoot**. Its closed-loop DC gain is **0.125**, so under the particular unscaled law \(u=r-Kx\), a unit reference produces a large **87.5% steady-state tracking error**. Pole placement improves the transient but does not, by itself, ensure unit-reference tracking.

### Stage C — State feedback with integral action

Introduce an integral state driven by the tracking error:

\[
\dot{x}_I=r-y,\qquad u=-Kx+K_Ix_I.
\]

The augmented system used for pole placement is

\[
A_a=\begin{bmatrix}A&0\\-C&0\end{bmatrix},\qquad
B_a=\begin{bmatrix}B\\0\end{bmatrix}.
\]

The selected poles are \(-2.8\pm j2.8566\) and \(-14\), corresponding to

\[
(s^2+5.6s+16)(s+14).
\]

The script `state_space_model_validation3.m` calculates the augmented gain with MATLAB's `place` function and uses the sign convention \(K_I=-K_{aug}(3)\). Approximate gains are

\[
\boxed{K=[3.8\ \ -0.81],\qquad K_I=112}.
\]

**Development observation:** the integral-control MATLAB analysis reported **1.5681 s settling time**, **4.3609% overshoot**, **1 rad/s final speed**, and **0% theoretical steady-state tracking error**. These figures come from the reported design/simulation results; the corresponding Simulink model and repeatable logs should be committed with the project.

> **Important:** the integral-controller \(K\) replaces the earlier non-integral feedback gain. They must not be mixed.

### Stage D — Full-order Luenberger state observer

Only angular speed is measured, while armature current and speed are estimated:

\[
\dot{\hat{x}}=A\hat{x}+Bu+K_E(y-C\hat{x}).
\]

An equivalent implementation is

\[
\dot{\hat{x}}=(A-K_EC)\hat{x}+Bu+K_Ey.
\]

Use **one** of these two equivalent forms—do not apply \(-K_EC\hat{x}\) twice.

The selected observer poles are

\[
p_{E,1/2}=-14\pm j2.8566.
\]

The script calculates the observer gain using an observability/canonical-coordinate transformation:

\[
M_o=\begin{bmatrix}C\\CA\end{bmatrix},\qquad
T_o=M^TM_o,\qquad K_E=T_o^{-1}K_{E,\mathrm{canonical}}.
\]

The reported gains are

\[
K_{E,\mathrm{canonical}}\approx\begin{bmatrix}16\\184.1402\end{bmatrix},\qquad
\boxed{K_E\approx\begin{bmatrix}152.1402\\16\end{bmatrix}}.
\]

The estimation-error dynamics are

\[
\dot{\tilde{x}}=(A-K_EC)\tilde{x}.
\]

Both observer poles have negative real parts; the reported MATLAB pole-matching error was approximately \(3.79\times10^{-15}\). In the development scopes, estimated and actual current/speed traces visually converged after the Simulink observer implementation was corrected. A dedicated nonzero initial-estimation-error test and quantitative error traces are recommended before claiming full observer validation.

### Stage E — Observer-based tracking control (next integration step)

The final intended architecture uses the estimated state and integral error together:

\[
u=-K\hat{x}+K_Ix_I,\qquad \dot{x}_I=r-y.
\]

This **combined** architecture is a future integration/verification task; do not confuse it with the separately tested integral controller and observer.

## 4. Reported Performance Summary

| Configuration | Settling time | Overshoot | Final speed for unit input/reference | Steady-state interpretation |
| --- | ---: | ---: | ---: | --- |
| Original motor, 1 V open loop | ~3.0748 s | 0% | ~0.0999 rad/s | Not a closed-loop tracking error |
| State feedback, \(u=r-Kx\) | ~1.4947 s | ~4.5988% | ~0.125 rad/s | ~87.5% error vs. 1 rad/s reference |
| State feedback + integrator | ~1.5681 s | ~4.3609% | ~1.0000 rad/s | ~0% nominal tracking error |
| Standalone observer | — | — | Estimates converge toward modeled plant states | Estimation quality, not speed-tracking performance |

*Numbers above were recorded during development and are provided for traceability, not claimed to have been independently rerun as part of this README preparation. Simulink experiments shown in development used a step at approximately t = 1 s; comparisons of response times should consistently account for input timing.*

## 5. MATLAB Scripts Reviewed

The following scripts have been supplied and inspected:

| Script | Purpose | Execution notes |
| --- | --- | --- |
| `state_space_model_validation.m` | Original open-loop model, transfer function, and performance report | Expects a populated `out.speed_ss` timeseries from a Simulink run; **remove the stray standalone Arabic diacritic character after `sys = ss(A,B,C,D)` before running**. |
| `state_space_model_validation2.m` | State-feedback and observer gain design | Duplicates `State_Feedback_State_Observer.m` in the supplied files; keep one authoritative version if desired. |
| `state_space_model_validation3.m` | State feedback with integral action | Depends on `A`, `B`, and `C` already being defined in the MATLAB workspace; run after a plant-initialization script. Replaces `K` with the augmented-design gain. |
| `State_Feedback_State_Observer.m` | Standalone plant initialization, state-feedback gain, observer gain, and pole/stability checks | Clears the workspace and creates `A`, `B`, `C`, `D`, `K`, `KE`, and `Ae`. Uses the **non-integral** `K`. |

**Note on the script names:** these are the supplied filenames; the `state_space_model_validation2.m` file is a controller/observer design script despite its name. MATLAB scripts do not automatically update the gains inside a Simulink model unless that model uses the same workspace variables.

## 6. Running the Project

### Prerequisites

- MATLAB with Control System Toolbox (`ss`, `tf`, `ctrb`, `obsv`, `pole`, `stepinfo`, and `place`).
- Simulink to execute the `.slx` diagrams.

### Suggested reproducible order

1. Open MATLAB and set the working directory to this project folder (or add the scripts folder to the path).
2. Run `State_Feedback_State_Observer.m` for the **non-integral state feedback + observer** experiment. This populates `K`, `KE`, and `Ae`.
3. Open the corresponding observer `.slx` model and simulate. Check that the observer receives the **same actual motor voltage** as the plant, that feedback uses the intended `K` gain, and that the chosen observer equation is implemented consistently.
4. For the **integral-controller** experiment, initialize `A`, `B`, and `C` first, then run `state_space_model_validation3.m` to populate the **different** integral-controller values of `K` and `Ki`. Open the matching integral-control `.slx` model and simulate.
5. For open-loop performance reporting, run the open-loop Simulink model so `out.speed_ss` exists and then run the corrected `state_space_model_validation.m`.

**Workspace caution:** these scripts use common symbols such as `K`. Running the observer script after the integral-controller script restores the **non-integral** feedback `K`. Always rerun the correct initialization/design script before running its corresponding Simulink model.

### Simulink model inventory

The `.slx` files were not included in the current upload. Once added, update this section with their exact filenames and functions, e.g. *open-loop plant*, *state-feedback*, *state-feedback with integral action*, and *plant with observer*. Do not assume those names exist until the files are supplied.

## 7. Validation and Limitations

- **Model equivalence:** the analytic state-space transfer function equals \(2/(s^2+12s+20.02)\).
- **Controllability and observability:** both rank tests are 2 for this two-state motor model.
- **Pole placement:** MATLAB-derived state-feedback and observer eigenvalues match the desired design poles to numerical precision.
- **Integral tracking:** reported nominal model response satisfies the stated settling-time, overshoot, and steady-state-error targets.
- **Observer testing:** visually overlapping real/estimated traces were shown. A deliberately nonzero observer initial condition plus numerical estimation-error metrics would strengthen the evidence.
- **Not yet demonstrated:** final observer-based **integral** controller simulation, actuator-voltage limits, measurement noise, disturbance rejection, parameter uncertainty, or hardware tests.
- **Software reproducibility:** MATLAB/Simulink execution and compatibility have not been independently tested while preparing this README; exact toolbox versions, model paths, and simulation settings should be documented with the `.slx` uploads.

## 8. Possible Extensions

- Connect estimated states to the integral-feedback controller and validate all three requirements again.
- Test \(\hat{x}(0)\ne x(0)\) and log \(i-\hat{i}\) and \(\omega-\hat\omega\).
- Compare observer-based feedback against direct state feedback under identical solver and input settings.
- Investigate voltage saturation/anti-windup, sensor noise, load torque disturbances, and parameter uncertainty.
- Export consistent figures, numeric reports, and Simulink screenshots for reproducible results.

---

**Repository:** [Control_System_MatLab](https://github.com/MohamedAldreamly/Control_System_MatLab)  
**Topic:** DC motor speed control, state-space modeling, canonical-transformation pole placement, integral feedback, and observer design.
