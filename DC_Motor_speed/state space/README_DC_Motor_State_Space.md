# DC Motor Speed Control — State-Space, Integral Feedback & Observer

**MATLAB & Simulink · Control Systems · Hand-Built State-Space Realization · Pole Placement · Full-Order Observer**

This project develops a DC motor speed-control system **step by step**, from physical modeling and open-loop validation through state feedback, integral tracking, and a Luenberger state observer. The Simulink models were assembled from matrix gains, sums, and integrators to make the state equations and signal paths explicit.

**Evidence-first documentation:** The figures below are the **actual screenshots captured during the project**, not regenerated idealized plots. Only the **corrected/final results** are used; failed intermediate implementations are discussed as engineering lessons without displaying error screenshots. Numerical measurements are those reported during development, not independently rerun for this README.

> **Implementation status:** Open-loop model, non-integral state feedback, integral state feedback, and a separate state-observer model have been simulated. The final **observer-based integral feedback** configuration has **not** been demonstrated as one connected Simulink system. `.slx` files were not attached to this README package and must be added separately.

## 1. Design target and experimental sequence

| Requirement | Target |
|:--|--:|
| Reference speed for closed-loop tests | 1 rad/s |
| Settling time (2% criterion) | < 2 s |
| Overshoot | < 5% |
| Steady-state tracking error | < 1% |
| Stability | Closed-loop poles in left half-plane |

**Test distinctions:** The open-loop input is a **1 V armature-voltage step**; it is not a speed-reference controller. In the feedback and integral stages, `r = 1` is the reference signal in the implemented control laws. Several Simulink screenshots show the step occurring at **t = 1 s**; MATLAB's analysis based on a step at t = 0 s has a shifted time origin. Comparisons must account for the input timing.

### At-a-glance performance

| Configuration | 2% settling time | Overshoot | Final speed | Difference from 1 rad/s target |
|:--|--:|--:|--:|--:|
| Open-loop, 1 V step | 3.0748 s | 0% | 0.0999 rad/s | 90.01% *design-gap*, not closed-loop tracking error |
| State feedback, no integrator | 1.4947 s | 4.5988% | 0.1250 rad/s | 87.50% |
| State feedback **with integrator** | **1.5681 s** | **4.3609%** | **1.0000 rad/s** | **0% nominal** |

*The quoted timing and overshoot values come from the MATLAB performance outputs shown below. They must not be silently replaced by estimates read from scope screenshots.*

---

## 2. Plant: from physical equations to state-space model

Electrical and mechanical dynamics:

$$
L\dot i = V-Ri-K_e\omega, \qquad J\dot\omega=K_t i-b\omega.
$$

| Parameter | Symbol | Value | Units |
|:--|:--:|--:|:--|
| Rotor inertia | $J$ | 0.01 | kg·m² |
| Viscous friction | $b$ | 0.1 | N·m·s/rad |
| Torque constant | $K_t$ | 0.01 | N·m/A |
| Back EMF constant | $K_e$ | 0.01 | V·s/rad |
| Armature resistance | $R$ | 1 | Ω |
| Armature inductance | $L$ | 0.5 | H |

For $x=[i,\omega]^T$, $u=V$, and $y=\omega$:

$$
\dot x=Ax+Bu,\quad y=Cx+Du
$$

$$
A=\begin{bmatrix}-2&-0.02\\1&-10\end{bmatrix},\quad
B=\begin{bmatrix}2\\0\end{bmatrix},\quad
C=\begin{bmatrix}0&1\end{bmatrix},\quad D=0.
$$

$$
\boxed{G(s)=C(sI-A)^{-1}B+D=\frac{2}{s^2+12s+20.02}}.
$$

![MATLAB state-space and transfer-function agreement](assets/results/01_matlab_model_equivalence.png)

**Figure 1 — Equivalent models in MATLAB.** The calculated state-space transfer function and the originally obtained transfer function agree algebraically, and their step-response curves overlap. This is the reference for implementing the state equations manually in Simulink.

![Manual state-space Simulink implementation](assets/results/02_manual_state_space_simulink.png)

**Figure 2 — Original motor realized from first principles.** The plant implements $\dot x=Ax+Bu$ and $y=Cx+Du$. The integrator outputs the two-component state vector $x$, rather than using a black-box State-Space block.

### Open-loop simulation

![Open-loop motor speed response](assets/results/03_open_loop_scope.png)

**Figure 3 — Recorded motor output.** The speed settles at approximately 0.0999 rad/s under a 1 V input. The displayed signal begins responding around t = 1 s because of the block's Step time.

![Open-loop MATLAB performance metrics](assets/results/04_open_loop_performance.png)

**Figure 4 — Measured open-loop performance.** The reported rise time is **1.1448 s**, settling time **3.0748 s**, overshoot **0%**, and final speed **0.0999 rad/s**. The numerical difference from a *separate 1 rad/s design goal* is $|1-0.0999|/1\times100\approx90.01\%$. This is **not** evidence of a faulty voltage-to-speed plant model or a closed-loop tracking failure: the plant is driven by voltage, not by a speed-command loop.

**Interpretation:** The plant is stable, but the open-loop settling time exceeds the 2 s design requirement, and an unscaled 1 V step cannot produce 1 rad/s. These observations motivate feedback design.

> **Model validation detail:** An early numerical maximum-difference calculation compared steps starting at different times and incorrectly suggested a very large model mismatch. After aligning the actual input timing and resampling the variable-step Simulink output, the recorded maximum absolute discrepancy was **$5.5262\times10^{-4}$ rad/s** (approximately 0.55% of the steady speed). That value is a *model-to-model transient difference*, **not** the 90.01% target-speed difference. The remaining discrepancy may reflect time-grid interpolation and solver settings; no independent numerical rerun is claimed.

---

## 3. State feedback without integral action

Apply the state-feedback control law

$$
\boxed{u=r-Kx}, \qquad \dot x=(A-BK)x+Br.
$$

### Pole-placement derivation

The intended damping and natural frequency are $\zeta=0.7$ and $\omega_n=4$ rad/s. They produce the target characteristic equation

$$
s^2+2\zeta\omega_n s+\omega_n^2=s^2+5.6s+16
$$

with poles $p_{1,2}=-2.8\pm j2.8566$.

We use the project's **canonical-coordinate transformation** rather than treating gain design as a black box:

$$
M_c=[B\ AB]=\begin{bmatrix}2&-4\\0&2\end{bmatrix},\quad
M=\begin{bmatrix}1&12\\0&1\end{bmatrix},\quad
T_c=M_cM=\begin{bmatrix}2&20\\0&2\end{bmatrix}.
$$

$$
K_{canonical}=[5.6-12,\;16-20.02]=[-6.4,\;-4.02]
$$

$$
\boxed{K=K_{canonical}T_c^{-1}=[-3.2,\;29.99]}.
$$

**Note:** $T_c$ is a $2\times2$ coordinate-transformation matrix; $K$ is a $1\times2$ control gain. They are not interchangeable.

![State-feedback controller Simulink diagram](assets/results/05_state_feedback_simulink.png)

**Figure 5 — Feedback signal path.** The plant is still constructed from the original state equations. $Kx$ is subtracted from the reference, forming $u=r-Kx$.

![State-feedback MATLAB results](assets/results/06_state_feedback_performance.png)

**Figure 6 — State-feedback-only numerical results.** The reported settling time is **1.4947 s** and overshoot **4.5988%**: both meet their transient specifications. However, the final speed is **0.1250 rad/s** and the 1 rad/s reference error is **87.5%**.

This behavior is consistent with

$$
G_{CL}(s)=\frac{2}{s^2+5.6s+16}, \qquad G_{CL}(0)=\frac{2}{16}=0.125.
$$

**Design decision:** Plain pole-placement feedback meets the transient requirements but does **not** satisfy the tracking-accuracy requirement for the implemented $u=r-Kx$ law. Integral action is introduced next.

---

## 4. State feedback with integral action

Define a new state that accumulates output error:

$$
\dot x_I=r-y, \qquad \boxed{u=-Kx+K_Ix_I}.
$$

The augmented system for pole placement is

$$
A_a=\begin{bmatrix}A&0\\-C&0\end{bmatrix},\qquad B_a=\begin{bmatrix}B\\0\end{bmatrix}.
$$

Choose $-2.8\pm j2.8566$ plus an additional pole near $-14$:

$$
(s^2+5.6s+16)(s+14)=s^3+19.6s^2+94.4s+224.
$$

With the project's sign convention ($K_I=-K_{aug}(3)$), the nominal design gives

$$
\boxed{K\approx[3.8,\;-0.81],\qquad K_I\approx112}.
$$

**These replace the no-integrator gain**; using $[-3.2,29.99]$ with the integral gain from this calculation is not the verified design.

![Corrected integral-feedback Simulink diagram](assets/results/07_integral_feedback_simulink.png)

**Figure 7 — Corrected integral feedback implementation.** The error $r-y$ enters the integrator and its $K_I$ gain. The control input must be **$+K_Ix_I-Kx$**, so the sum immediately before $B$ has a positive integral path and a negative state-feedback path. Constant $K_I$ can equivalently be placed immediately before or after the integrator for zero initial conditions.

![Correct integral-controller step response](assets/results/08_integral_feedback_scope.png)

**Figure 8 — Simulink response after correcting the control signs.** The measured speed now approaches the target **1 rad/s**, with a small transient overshoot. The screenshot's initial flat segment reflects the Step time of 1 s.

![Integral-controller performance and tracking error](assets/results/09_integral_feedback_performance.png)

**Figure 9 — Recorded MATLAB integral-controller results.** The reported **1.5681 s settling time**, **4.3609% overshoot**, **1.0000 rad/s final value**, and **0% nominal steady-state error** satisfy all three stated speed-response requirements.

**Engineering lesson:** During implementation, the integral path briefly made the response diverge, although the independently computed closed-loop poles were stable. The eventual fix was the sign convention at the motor-input summing junction: $u=K_Ix_I-Kx$. A stable algebraic model does not guarantee a correctly wired Simulink block diagram. Only the **successful corrected** diagram and scope are presented above.

---

## 5. Full-order Luenberger state observer

The measured output is motor speed $y=\omega$, while the observer estimates both armature current and speed:

$$
\boxed{\dot{\hat x}=A\hat x+Bu+K_E(y-C\hat x)}.
$$

Equivalently,

$$
\dot{\hat x}=(A-K_EC)\hat x+Bu+K_Ey.
$$

**Use exactly one equivalent implementation.** Combining the $A-K_EC$ gain with a separate $K_E(y-C\hat x)$ correction subtracts the estimated-output feedback twice and does not implement the specified observer.

### Observer placement via canonical transformation

The observability matrix has full rank:

$$
M_o=\begin{bmatrix}C\\CA\end{bmatrix}
=\begin{bmatrix}0&1\\1&-10\end{bmatrix}, \qquad \mathrm{rank}(M_o)=2.
$$

For desired observer poles $-14\pm j2.8566$, the target polynomial is approximately $s^2+28s+204.1602$. The coordinate transformation and canonical gain are

$$
T_o=M^TM_o=\begin{bmatrix}0&1\\1&2\end{bmatrix},\qquad
K_{E,canonical}\approx\begin{bmatrix}16\\184.1402\end{bmatrix}.
$$

![Canonical observer gain from MATLAB](assets/results/10_observer_canonical_gain.png)

**Figure 10 — Canonical gain.** This value is an **intermediate design result**, defined in canonical coordinates, not the matrix gain to apply directly to the original motor's state vector.

Transforming back to the original $[i,\omega]^T$ coordinates:

$$
\boxed{K_E=T_o^{-1}K_{E,canonical}\approx\begin{bmatrix}152.1402\\16\end{bmatrix}}.
$$

![Final observer gain and pole calculation](assets/results/11_observer_gain_and_poles.png)

**Figure 11 — Observer synthesis validation.** The calculated observer poles are $-14\pm j2.8566$ and `Observer_Stable = 1`. MATLAB reported a desired-versus-actual pole mismatch of approximately **$3.7943\times10^{-15}$**, i.e., numerical roundoff.

### Observer implementation and estimated-state comparison

![Working plant and observer model](assets/results/12_observer_simulink.png)

**Figure 12 — Manually assembled plant and observer.** The upper branch is the physical motor model, and the lower branch is the observer. Both must receive the same actual motor voltage. The observer uses the original gain $K_E$, not $K_{E,canonical}$. MATLAB variables `K` and `KE` have different dimensions and purposes: $K\in\mathbb{R}^{1\times2}$ for feedback and $K_E\in\mathbb{R}^{2\times1}$ for injection of output error.

![MATLAB controller and observer stability output](assets/results/13_observer_stability.png)

**Figure 13 — MATLAB checks of feedback and observer poles.** The separate state-feedback gain $K=[-3.2,29.99]$ and observer gain $K_E\approx[152.1402;16]$ both yield left-half-plane poles. The observer was tested with the **non-integral** feedback experiment; this screenshot does not establish combined observer-plus-integral controller performance.

![Final successful observer state comparisons](assets/results/14_observer_final_validation_scopes.png)

**Figure 14 — Corrected Simulink scopes (final recorded comparison).** The plant speed and observer speed both approach approximately **0.125 rad/s**; the current and speed comparison scopes show the real and estimated traces visually overlapping. The current traces settle at roughly **1.25 A**. The speed agrees with the **no-integrator** feedback steady-state value; it is **not** the 1 rad/s integral-control result.

**Interpretation and scope of evidence:** The final screenshots are consistent with a correctly operating nominal observer under the displayed initial conditions. They do **not** yet prove recovery from a deliberate initial state-estimation mismatch, nor quantify estimation errors in noisy or uncertain conditions. Those tests remain open.

---

## 6. What the results establish—and what they do not

| Claim | Evidence | Status |
|:--|:--|:--|
| Plant state-space and TF match | Figure 1; analytic expression | **Verified analytically; illustrated** |
| Open-loop motor dynamics implemented | Figures 2–4 | **Demonstrated** |
| State feedback improves settling time | Figures 5–6 | **Demonstrated** |
| State feedback alone tracks 1 rad/s | Figure 6 | **No** — 87.5% tracking error |
| Integral feedback meets the 3 response requirements | Figures 7–9 | **Demonstrated for nominal tested model** |
| Observer gain places its desired poles | Figures 10–11, 13 | **Verified mathematically** |
| Observer reproduces nominal motor states | Figures 12, 14 | **Visually demonstrated** |
| Observer converges from imposed wrong initial state | Not supplied | **Not verified** |
| Observer-based integral controller meets all 3 specs | Not supplied | **Not verified** |
| Actuator saturation, uncertainty, load disturbance, sensor noise, hardware test | Not supplied | **Not verified** |

## 7. Included scripts and execution notes

The supplied scripts are preserved **as uploaded** in [`scripts/`](scripts/), with no claim that they have been executed during this packaging step:

| File | Role | Important note |
|:--|:--|:--|
| [`state_space_model_validation.m`](scripts/state_space_model_validation.m) | Original motor matrices, TF, open-loop Simulink performance | Needs `out.speed_ss` from its Simulink experiment; uploaded file includes an extraneous standalone Arabic mark after `sys = ss(A,B,C,D)`—remove it before running. |
| [`state_space_model_validation2.m`](scripts/state_space_model_validation2.m) | State-feedback and observer design | Essentially duplicates the combined controller/observer script below. |
| [`state_space_model_validation3.m`](scripts/state_space_model_validation3.m) | Augmented integral pole placement and performance | Requires `A`, `B`, `C` already defined in the MATLAB workspace; overwrites `K` with the **integral** controller gain. |
| [`State_Feedback_State_Observer.m`](scripts/State_Feedback_State_Observer.m) | Non-integral $K$, observer $K_E$, and $A_e$ | Initializes motor matrices and calculates `K`, `KE`, `Ae`; begins with `clear`. |

**Prerequisites:** MATLAB, Control System Toolbox, and Simulink. The `.slx` models (open-loop motor, plain feedback, integral feedback, plant + observer) are **not contained in this package**. Save and commit them next to their associated stage, then update the README with the *actual* filenames.

**Workspace gotcha:** `clear` removes controller gains. Running the combined observer script calculates the **non-integral** $K=[-3.2,29.99]$. Running the integral-controller script subsequently calculates **different** $K$ and `Ki`. Before launching Simulink, run the script for the model being tested. The observer implementation can be either `A*xhat + B*u + KE*(y-yhat)` or `Ae*xhat + B*u + KE*y`; do not combine them.

## 8. Next engineering milestone

Implement and evaluate **observer-based integral control**:

$$
\dot x_I=r-y,\qquad u=-K_{int}\hat x+K_Ix_I.
$$

A complete validation should use the **integral-controller** gains, deliberately set $\hat x(0)\ne x(0)$, log the errors $i-\hat i$ and $\omega-\hat\omega$, measure speed tracking performance and motor input voltage, and verify the settling-time, overshoot, and error requirements again. No success claim is made for this untested integration.

---

**Repository:** [MohamedAldreamly/Control_System_MatLab](https://github.com/MohamedAldreamly/Control_System_MatLab)

**Image integrity:** Each illustration is a copy of the user's actual project screenshot. Markdown references use relative paths, so **commit the entire `assets/results/` folder alongside `README.md`** or GitHub will show broken images.
