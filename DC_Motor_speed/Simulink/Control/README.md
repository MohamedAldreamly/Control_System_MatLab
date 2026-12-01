# DC Motor Speed Control — Simulink Controller Implementation

> **Status:** v0.2 — Practical Root Locus, Frequency Response, and PID-family validation documented with original simulation screenshots. The validated original PID is retained as the accepted baseline; a PID Tuner candidate is recorded separately and fails the overshoot criterion.

## Purpose and scope

This section documents **practical closed-loop controller implementation in Simulink** for the DC motor already developed and validated under [`../Modeling/`](../Modeling/). The modeling and transfer-function extraction steps are not duplicated here. The analytic design derivations live in the separate `Control/Root_Locus/` and `Control/Frequency_Response/` sections of the repository.

The speed reference is **1 rad/s**. The controller output is an applied **armature voltage**; motor output and feedback are angular speed (rad/s). The architecture for every experiment is:

```text
Speed reference (Step = 1 rad/s)
      | 
      v
 [Sum (+, −)] --> [Controller] --> [DC Motor mathematical subsystem] --> Speed --> Scope / To Workspace
      ^                                                             |
      +----------------------- unity negative feedback -------------+
```

Plant transfer function (voltage → speed), obtained in Modeling:

$$
P(s)=\frac{\Omega(s)}{V(s)}=\frac{2}{s^2+12s+20.02}.
$$

Motor parameters used by the subsystem:

| Parameter | J | b | Kt = Ke | R | L |
|---|---:|---:|---:|---:|---:|
| Value | 0.01 | 0.1 | 0.01 | 1 | 0.5 |

Design requirements (2% settling band): **settling time < 2 s; maximum overshoot < 5%; steady-state tracking error < 1%**.

## 1. Root Locus — practical Simulink implementation

### 1.1 P controller (gain-only baseline)

The analytically selected root-locus controller was:

$$C_{P,RL}(s)=K_p=9.99.$$

The associated closed-loop transfer function is:

$$T_{P,RL}(s)=\frac{19.98}{s^2+12s+40}.$$

With a unit-speed reference, the closed-loop DC gain is $19.98/40 = 0.4995$, giving **final speed ≈ 0.4995 rad/s and tracking error ≈ 50.05%**. The user observed the approximately 0.4995 rad/s steady output in Simulink. This gain-only design **fails** the steady-state error requirement. Detailed Simulink timing metrics for the P-only Root Locus case were **not recorded**, and are therefore omitted.

### 1.2 Analytical Lag controller

$$
C_{\mathrm{lag,RL}}(s)=15.96172656\frac{s+2.35231031}{s+0.018848957}.
$$

Simulink `Transfer Fcn` configuration:

```matlab
num_lag_rl = 15.96172656 * [1 2.35231031];
den_lag_rl = [1 0.018848957];
```

![Root Locus Lag controller wired to motor subsystem](figures/root_locus_lag_model.png)

*Figure 1. Implemented analytical Lag controller with unity negative feedback and speed measurement.*

![Root Locus Lag step response](figures/root_locus_lag_scope.png)

*Figure 2. Recorded Root Locus Lag response in Simulink.*

![Root Locus Lag MATLAB response measurements](figures/root_locus_lag_measured_results.png)

*Figure 3. Actual MATLAB measurements extracted from the Simulink output.*

| Measured metric | Simulink |
|---|---:|
| Rise time | 0.4458 s |
| Settling time | 1.3630 s |
| Overshoot | 3.7770% |
| Peak speed | 1.0326 rad/s |
| Peak time | 0.9520 s |
| Final recorded speed | 0.9950 rad/s |
| Measured tracking error | 0.5000% |

**Outcome:** The analytical Root Locus Lag satisfies the specified speed, overshoot, and tracking-error requirements based on recorded measurements.

## 2. Frequency Response — practical Simulink implementation

The following controllers were tested using the **same plant subsystem** and unity-feedback architecture. Their parameters are distinct from the Root Locus controllers; do not interchange the two Lag compensators.

### 2.1 P controller — 60° design phase margin

$$C_{P,FR}(s)=K_{P,FR}\approx63.3.$$

The design target was $PM=60^\circ$ at a gain crossover frequency near $9.12\,\mathrm{rad/s}$. In Simulink, the controller is a `Gain` block parameterized by `K_P_FR`.

![Frequency Response P controller model](figures/frequency_p_model.png)

*Figure 4. Frequency Response P controller implemented as a single Gain block.*

![Frequency Response P controller scope](figures/frequency_p_scope.png)

*Figure 5. Measured P-controller speed response.*

![Frequency Response P controller measurements](figures/frequency_p_measured_results.png)

*Figure 6. MATLAB `stepinfo` results recorded from the Simulink run.*

| Measured metric | Value |
|---|---:|
| Rise time | 0.1397 s |
| Settling time | 0.6684 s |
| Overshoot | 15.3079% |
| Peak speed | 0.9954 rad/s |
| Peak time | 0.2679 s |
| Speed at end of run | 0.8633 rad/s |
| Tracking error at end of run | 13.6722% |

**Outcome:** Settling time passes; overshoot and tracking error **fail**. Note: overshoot is relative to the response's own final value, not the 1 rad/s reference.

### 2.2 Lag compensator — crossover target 5 rad/s

Target: gain crossover $5\,\mathrm{rad/s}$, approximately $-15^\circ$ lag-phase allowance, and approximately **0.5%** theoretical steady-state error.

$$
C_{\mathrm{lag,FR}}(s)=29.046492\frac{s+1.361040}{s+0.0198462}.
$$

```matlab
num_Lag_FR = 29.046492 * [1 1.361040];
den_Lag_FR = [1 0.0198462];
```

![Frequency Response Lag controller model](figures/frequency_lag_model.png)

*Figure 7. Frequency Response Lag realized with a Transfer Fcn block.*

![Frequency Response Lag response](figures/frequency_lag_scope.png)

*Figure 8. Smooth rise and negligible measured overshoot with Lag compensation.*

![Frequency Response Lag MATLAB measurements](figures/frequency_lag_measured_results.png)

*Figure 9. Actual measured Lag results.*

| Measured metric | Value |
|---|---:|
| Rise time | 0.3123 s |
| Settling time | 1.5021 s |
| Overshoot | 0% |
| Speed at 5 s | 0.9947 rad/s |
| Tracking error at 5 s | 0.5285% |
| Theoretical steady-state error | ≈ 0.5% |

**Outcome:** All three requirements pass. The distinction between **finite-time measured error (at 5 s)** and true steady-state error is intentional.

### 2.3 Lead–Lag compensator — 10 rad/s, 65° targets

$$
C_{\mathrm{LeadLag,FR}}(s)=56.42824
\frac{s+0.9006}{s+0.025512}
\frac{1+0.127268s}{1+0.078575s}.
$$

The implemented controller uses two cascaded `Transfer Fcn` blocks. The screenshot places **Lead then Lag**. This is equivalent to Lag then Lead for these ideal LTI transfer functions because the cascade product is commutative.

```matlab
num_lag_ll  = 56.42824 * [1 0.9006];
den_lag_ll  = [1 0.025512];
num_lead_ll = [0.127268 1];
den_lead_ll = [0.078575 1];
```

![Frequency Response Lead-Lag Simulink model](figures/frequency_lead_lag_model.png)

*Figure 10. Lead and Lag transfer-function blocks cascaded before the motor.*

![Frequency Response Lead-Lag scope](figures/frequency_lead_lag_scope.png)

*Figure 11. Lead–Lag response recorded at a 5-second simulation horizon.*

![Frequency Response Lead-Lag MATLAB measurements](figures/frequency_lead_lag_measured_results.png)

*Figure 12. Actual measured Lead–Lag results.*

| Measured metric | Value |
|---|---:|
| Rise time | 0.1552 s |
| Settling time | 1.8089 s |
| Overshoot | 0.9990% |
| Peak speed | 1.0034 rad/s |
| Peak time | 0.2813 s |
| Speed at 5 s | 0.993439 rad/s |
| Tracking error at 5 s | 0.6561% |
| Theoretical steady-state error | ≈ 0.5% |

**Outcome:** All requirements pass. Lead–Lag rises considerably faster than the Frequency Response Lag compensator, but has a **longer measured settling time** (1.8089 s vs 1.5021 s). At 5 s, its error is still moving toward the predicted asymptote; the measurement at 5 s must not be labeled an exact steady-state error.

## 3. Consolidated simulation results

Measurements below come from the user's **actual Simulink runs**, not synthetic curves. All experiments use a 1 rad/s speed reference.

| Method | Controller | Rise (s) | Settling (s) | Overshoot | End-run tracking error | Requirements |
|---|---|---:|---:|---:|---:|---|
| Root Locus | P (9.99) | — | — | — | ≈50.05% | **Fail** — error |
| Root Locus | Lag | 0.4458 | 1.3630 | 3.7770% | 0.5000% | **Pass** |
| Frequency Response | P | 0.1397 | 0.6684 | 15.3079% | 13.6722% | **Fail** — overshoot, error |
| Frequency Response | Lag | 0.3123 | 1.5021 | 0% | 0.5285% at 5 s | **Pass** |
| Frequency Response | Lead–Lag | 0.1552 | 1.8089 | 0.9990% | 0.6561% at 5 s | **Pass** |

**Interpretation.** Proportional-only control does not satisfy all tracking requirements. Both Lag variants and the Frequency Response Lead–Lag satisfy the target specifications; they trade rise time, settling time, overshoot, and robustness differently. Measured time-domain performance does not itself verify the Bode phase-margin target. Frequency-domain margin verification belongs to the theoretical Frequency Response analysis, or must be measured separately.

## 4. Reproduce the measurement workflow

Use a `To Workspace` block connected to the **motor speed** signal (not position), configured as a timeseries. With Simulink single simulation output enabled, the exported signal is accessible through `out.<variable_name>`:

```matlab
% Example: select the actual output for the active test
speed_data = out.speed_lead_lag_fr;  % change to actual To Workspace variable

t = speed_data.Time;
y = speed_data.Data;

info = stepinfo(y, t, y(end));
final_sampled_speed = y(end);
error_at_end_percent = abs(1 - final_sampled_speed)*100;

disp(info)
fprintf('Speed at %.3f s = %.6f rad/s\\n',t(end),final_sampled_speed)
fprintf('Error at %.3f s = %.4f %%\\n',t(end),error_at_end_percent)
```

`stepinfo(y,t,y(end))` uses the **last recorded sample as the final value** for evaluating response characteristics. This can differ slightly from the true asymptotic value if the response has not fully converged. For theoretical error, use the DC gain of the corresponding closed-loop transfer function.

## 5. PID-family controls — Simulink validation

This experiment uses the same 1 rad/s speed reference, mathematical DC motor subsystem, continuous-time controller, **parallel form**, and unity negative feedback. The original controller gains are taken from the previously established analytical PID design; an alternative exploratory pole-placement set was briefly simulated but is **not** the accepted original design.

### 5.1 Original P, PI, and PID design values

| Controller | Proportional gain Kp | Integral gain Ki | Derivative gain Kd |
|---|---:|---:|---:|
| Original P | 18.115 | 0 | 0 |
| Original PI | 13.99 | 32 | 0 |
| Original PID | 102.49 | 312.5 | 10.5 |

The **original P** values and theoretical response are available in the analytical PID section, but no separate Simulink experiment or screenshots of this original P design were provided here. Do not confuse it with either the Root Locus P (9.99) or Frequency Response P (~63.3).

### 5.2 Original PI — measured validation

The PI block has `Controller = PI` or, equivalently, `Controller = PID` with `D = 0`; the Simulink screenshot uses PID-form with zero derivative gain.

$$C_{PI}(s)=13.99+\frac{32}{s}. $$

![Original PI model](figures/pid_original_pi_model.png)

*Figure 13. Original PI experiment and speed data export.*

![Original PI block and scope](figures/pid_original_pi_parameters_scope.png)

*Figure 14. Original PI block settings and measured step response.*

![Original PI metrics](figures/pid_original_pi_results.png)

*Figure 15. Actual MATLAB `stepinfo` results of original PI.*

| Metric | Original PI Simulink measurement |
|---|---:|
| Rise time | 0.5218 s |
| Settling time (2%) | 1.3640 s |
| Overshoot | 2.3351% |
| Peak speed | 1.0234 rad/s |
| Peak time | 1.1529 s |
| Speed sampled at 3 s | 1.0003 rad/s (rounded) |
| Tracking error sampled at 3 s | 0.0251% |
| Theoretical steady-state tracking error | 0% |

**PI result: Pass** for settling time, overshoot, and tracking error.

### 5.3 Original PID — accepted verified baseline

$$C_{PID,ideal}(s)=102.49+\frac{312.5}{s}+10.5s.$$

The **actual Simulink PID block** implements a *filtered derivative* with `N = 100`:

$$C_{PID,filtered}(s)=102.49+\frac{312.5}{s}+10.5\frac{100s}{s+100}. $$

The distinction matters when comparing theoretical ideal-PID and Simulink results.

![Original PID model](figures/pid_original_model.png)

*Figure 16. Original PID controller and speed logging.*

![Original PID settings and response](figures/pid_original_parameters_scope.png)

*Figure 17. Original PID settings: P=102.49, I=312.5, D=10.5, N=100; measured response.*

![Original PID measured results](figures/pid_original_results.png)

*Figure 18. Actual MATLAB `stepinfo` from the original PID Simulink run.*

| Metric | Original PID Simulink measurement | Original analytical report |
|---|---:|---:|
| Rise time | **0.0959 s** | 0.1192 s |
| Settling time (2%) | **0.7349 s** | 0.7359 s |
| Overshoot | **3.5703%** | 3.9984% |
| Peak speed | 1.0357 rad/s | — |
| Peak time | 0.4747 s | 0.4347 s |
| Speed sampled at 3 s | 1.0001 rad/s (rounded) | — |
| Tracking error sampled at 3 s | **0.0087%** | — |
| Theoretical steady-state tracking error | **0%** | 0% |

**Original PID result: Pass** on all three design requirements. It also has a shorter rise and settling time than the original PI, with slightly greater overshoot.

### 5.4 PID Tuner — experimental design candidate, not accepted

The user opened **PID Tuner** on the original PID block and experimented with the `Response Time` and `Transient Behavior` controls. The documented candidate used **Response Time = 0.1500 s** and **Transient Behavior = 0.762**. The tuner showed the following preview (not a newly validated Simulink run):

![PID Tuner interface](figures/pid_tuner_candidate_curve.png)

*Figure 19. Tuned response (solid) compared with original block response (dashed).*

![PID Tuner parameters and performance](figures/pid_tuner_candidate_parameters.png)

*Figure 20. PID Tuner's numeric prediction for tuned and original block configurations.*

| PID Tuner parameter or performance | Tuned candidate | Original block (tool estimate) |
|---|---:|---:|
| P | 85.529 | 102.49 |
| I | 255.101 | 312.5 |
| D | 6.8281 | 10.5 |
| Filter coefficient N | 1523.7706 | 100 |
| Rise time | 0.135 s | 0.0941 s |
| Settling time | 0.721 s | 0.733 s |
| Overshoot | **5.73%** | 3.59% |
| Peak response | 1.06 | 1.04 |
| Phase margin | 85.2° @ 13.3 rad/s | 84.1° @ 21 rad/s |
| Closed-loop stability | Stable | Stable |

**Decision:** The tuned candidate **fails** the strict overshoot requirement of < 5%, despite being stable and having a settling time < 2 s. It was **not confirmed as applied via `Update Block`**, nor validated by a new Simulink `stepinfo` run. Accordingly, the previously validated original PID remains the **accepted PID** for this version. A later successful tuner configuration can replace this candidate after Simulink verification. PID Tuner changes the derivative filter coefficient `N` in addition to P, I and D; these values must be documented together.

### 5.5 Original PI vs accepted original PID

| Metric | PI (measured) | PID (measured) |
|---|---:|---:|
| Rise time | 0.5218 s | **0.0959 s** |
| Settling time | 1.3640 s | **0.7349 s** |
| Overshoot | **2.3351%** | 3.5703% |
| Error at 3 s | 0.0251% | **0.0087%** |
| All requirements | **Pass** | **Pass** |

The measurements at 3 seconds are *finite-time tracking errors*, not the exact asymptotic error. With integral action and a stable closed loop, the ideal linear model has zero steady-state error to a step.

## Executable model and script inventory

The following native source files were found on the public GitHub repository during the documentation audit. `simulink/` is the **existing uploaded folder name**, not a duplicate of this documentation directory.

| Experiment / artifact | Native file |
|---|---|
| Root Locus controllers | [`simulink/DC_Motor_Simulink_Root_Locus.slx`](simulink/DC_Motor_Simulink_Root_Locus.slx) |
| Frequency Response P (variant A) | [`simulink/DC_Motor_Simulink_Frequency_P_only.slx`](simulink/DC_Motor_Simulink_Frequency_P_only.slx) |
| Frequency Response P (variant B) | [`simulink/DC_Motor_Simulink_Frequency_Response_P_only.slx`](simulink/DC_Motor_Simulink_Frequency_Response_P_only.slx) |
| Frequency Response Lag | [`simulink/DC_Motor_Simulink_Frequency_Lag.slx`](simulink/DC_Motor_Simulink_Frequency_Lag.slx) |
| Frequency Response Lead–Lag | [`simulink/DC_Motor_Simulink_Frequency_Lead_Lag.slx`](simulink/DC_Motor_Simulink_Frequency_Lead_Lag.slx) |
| PI/PID combined model | [`simulink/DC_Motor_PI_PID.slx`](simulink/DC_Motor_PI_PID.slx) |
| PID initialization | [`simulink/scripts/DC_Motor_PID_Controller.m`](simulink/scripts/DC_Motor_PID_Controller.m) |
| PI initialization | [`simulink/scripts/DC_Motor_PI_Controller.m`](simulink/scripts/DC_Motor_PI_Controller.m) |
| Lead–Lag initialization | [`simulink/scripts/DC_Motor_Frequency_lead_Lag.m`](simulink/scripts/DC_Motor_Frequency_lead_Lag.m) |
| Frequency Lag initialization | [`simulink/scripts/DC_Motor_Frequency_Lag.m`](simulink/scripts/DC_Motor_Frequency_Lag.m) |

The two P-only `.slx` files have similar names but **have not been verified as duplicates**; keep both until their block diagrams and contents are compared in MATLAB. MATLAB `.m` initialization scripts and the `.slx` models are version-controlled here, but full end-to-end replay of every model has **not** been independently verified in this documentation pass.

### Reproduction checklist

1. Open MATLAB with Simulink, Control System Toolbox, and any other required products available in your installation.
2. Open the chosen `.slx` model, then run its matching `.m` parameter script from `simulink/scripts/` (ensure the working directory or path resolves the file).
3. Set the 1 rad/s reference and the relevant simulation duration as described above.
4. Run the model; confirm the speed output and `To Workspace` signal name rather than assuming all models log the same variable.
5. Run the documented `stepinfo` commands **after** simulation; compare measurements with the recorded tables, noting the final-value argument and finite-time error horizon.

## Evidence and limitations

- Figures are actual screenshots supplied during the experiments. The missing PI, PID and PID Tuner screenshots are now included in this documentation patch.
- Existing model files were uploaded separately by the project author; this patch only adds or updates documentation and missing images.
- The verified original PID is retained as the accepted design. The PID Tuner candidate remains a **preview-only, unsuccessful** alternative.
