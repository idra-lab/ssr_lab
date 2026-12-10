# State Estimation for a Unicycle Robot: Dead Reckoning, KF and EKF

*Lecture notes for the `turtle_estimation`, `estimation_core` and `limo_estimation` ROS 2 packages*

---

## Contents

1. Problem statement
2. Robot model
3. Sensor models
4. Dead reckoning: why odometry drifts
5. Foundations: deriving the Kalman filter
6. Linear Kalman Filter (`kf`)
7. Extended Kalman Filter (`ekf`)
8. Covariances: what they mean and their dimensions
9. Update rates and timing
10. Test trajectories: straight line (lecture 1) and figure eight (lecture 2)
11. Experimental results
12. Limitations and exercises
13. From simulation to the real robot: LIMO with a LiDAR

Appendix: notation and parameters

---

## 1. Problem statement

We want to know where a mobile robot is: its **pose**

$$
\mathbf{x} = \begin{bmatrix} x & y & \theta \end{bmatrix}^\top,
$$

made of its position $(x, y)$ in the plane and its heading $\theta$. We cannot read the pose directly. We only have imperfect sensors:

1. **Wheel encoders**: fast (every simulation step), but they measure *velocities*. To get a pose we must integrate them, and the integration accumulates errors: the estimate **drifts**.
2. **An absolute pose sensor** (think GPS + compass): slow (5 Hz) and noisy, but its error **does not accumulate**. Every reading is the true pose plus fresh, independent noise.

Neither sensor is good enough alone. The goal of this lecture is to **fuse** them with a Kalman filter, and to see why the result is better than both.

The simulator (`turtlesim`) knows the true pose. We use it only to *generate* the sensor readings and to *evaluate* the estimators. The estimators never see it.

### 1.1 System architecture

```text
 pilot ───────/turtle1/cmd_vel──▶ turtlesim ──/turtle1/pose (ground truth)──▶ sensors
                                                                                  │
                    ┌────────────────────────────┬────────────────────────────────┤
                    ▼                            ▼                                ▼
          /sensors/velocity              /sensors/pose                 /sensors/odometry
          (v, ω), 62.5 Hz               (x, y, θ), 5 Hz               (dead reckoning)
                    │                            │                                │
                    └──────────┬─────────────────┘                                │
                               ▼                                                  │
                            kf, ekf ──/kf/odometry, /ekf/odometry──▶ tracer ◀─────┘
                                                                  (live plot)  
```

| Node | Role | Code |
|---|---|---|
| `straight_line` | Pilot of lecture 1: open loop, back and forth on a straight line, no turning | [straight_line.py](turtle_estimation/straight_line.py) |
| `figure_eight` | Pilot of lecture 2: open-loop figure eight | [figure_eight.py](turtle_estimation/figure_eight.py) |
| `sensors` | Turns the true pose into noisy sensor readings and integrates odometry | [sensors.py](turtle_estimation/sensors.py) |
| `kf` | Linear Kalman filter (constant-velocity model) | [estimator.py](../estimation_core/estimation_core/estimator.py) + [`LinearKF`](../estimation_core/estimation_core/filters.py#L40-L100) |
| `ekf` | Extended Kalman filter (unicycle model) | [estimator.py](../estimation_core/estimation_core/estimator.py) + [`UnicycleEKF`](../estimation_core/estimation_core/filters.py#L103-L141) |
| `tracer` | Live matplotlib view: true path (blue), measurements (orange dots), odometry (yellow, dashed), KF or EKF estimate (green) | [tracer.py](turtle_estimation/tracer.py) |
| `plotter` | Records the run; on Ctrl+C plots trajectory and position error with RMS | [plotter.py](turtle_estimation/plotter.py) |

The lab has two launch files, one per lecture:

| Lecture | Launch file | Pilot | Estimator | Trails |
|---|---|---|---|---|
| 1: linear KF | [linear_dynamics.launch.py](launch/linear_dynamics.launch.py) | `straight_line` | `kf` | odometry (yellow), KF (green) |
| 2: EKF | [nonlinear_dynamics.launch.py](launch/nonlinear_dynamics.launch.py) | `figure_eight` | `ekf` | odometry (yellow), EKF (green) |

Both start turtlesim, `sensors` and `tracer` too (`pilot:=false` to drive the turtle yourself, `plots:=false` to skip the plots on Ctrl+C). All nodes read their parameters from [config/params.yaml](config/params.yaml). The filter math lives in [filters.py](../estimation_core/estimation_core/filters.py), with no ROS dependency; [estimator.py](../estimation_core/estimation_core/estimator.py) only connects it to the topics.

The code is split into three ROS 2 packages, so that the *same* estimator runs in simulation and on the real robot:

| Package | Contents | Depends on |
|---|---|---|
| [`estimation_core`](../estimation_core) | filters (KF, EKF), the `kf`/`ekf` nodes, ROS helpers | `rclpy`, `numpy` |
| [`turtle_estimation`](.) | turtlesim only: `sensors`, `straight_line`, `figure_eight`, `tracer`, launch files | `estimation_core`, `turtlesim` |
| [`limo_estimation`](../limo_estimation) | LIMO only: sensor adapter, open-loop pilot, plots (Section 13) | `estimation_core` |

The interface between them is the three topics `/sensors/velocity`, `/sensors/pose` and `/sensors/odometry`. Whatever produces them (a simulator or a real robot), the estimators do not change. Everything runs on ROS 2 Humble and Jazzy.

---

## 2. Robot model

### 2.1 Unicycle kinematics

The robot is a **unicycle**: it moves forward with linear speed $v$ and rotates with angular speed (yaw rate) $\omega$. It cannot move sideways (*non-holonomic constraint*). In continuous time:

$$
\dot x = v\cos\theta, \qquad
\dot y = v\sin\theta, \qquad
\dot\theta = \omega .
$$

### 2.2 Differential drive

A real unicycle robot usually has two independently driven wheels of radius $r$, a distance $b$ apart (`wheel_radius`, `wheel_base`). Let $\dot\varphi_R, \dot\varphi_L$ be the angular velocities of the right and left wheel. Each wheel's ground speed is $r\dot\varphi$. The robot's speed is their average, and their difference makes it turn:

$$
\begin{bmatrix} v \\ \omega \end{bmatrix}
= \underbrace{r\begin{bmatrix} \tfrac12 & \tfrac12 \\[2pt] \tfrac1b & -\tfrac1b \end{bmatrix}}_{J}
\begin{bmatrix} \dot\varphi_R \\ \dot\varphi_L \end{bmatrix}.
$$

This is the **forward kinematics** ([`self.J`](turtle_estimation/sensors.py#L37-L38) in `sensors.py`). Inverting it (**inverse kinematics**) gives the wheel speeds that produce a desired motion:

$$
\dot\varphi_R = \frac{v + \omega b/2}{r}, \qquad
\dot\varphi_L = \frac{v - \omega b/2}{r}.
$$

*In the code:* [`read_encoders()`](turtle_estimation/sensors.py#L80-L99). In the code the wheel base $b$ is called `L` (parameter `wheel_base`).

### 2.3 Discretisation

Sensors deliver samples at discrete times $t_k$, with $\Delta t = t_k - t_{k-1}$ (about 16 ms in turtlesim). We integrate with **forward Euler**, i.e. we assume $v,\omega$ constant over the step:

$$
\mathbf{x}_k = f(\mathbf{x}_{k-1}, \mathbf{u}_k) =
\begin{bmatrix}
x_{k-1} + v_k \cos\theta_{k-1}\,\Delta t \\
y_{k-1} + v_k \sin\theta_{k-1}\,\Delta t \\
\theta_{k-1} + \omega_k\,\Delta t
\end{bmatrix},
\qquad
\mathbf{u}_k = \begin{bmatrix} v_k \\ \omega_k \end{bmatrix}.
$$

*In the code:* [`UnicycleEKF.predict()`](../estimation_core/estimation_core/filters.py#L130), one line.

The model is **nonlinear** in $\theta$ because of $\cos\theta$ and $\sin\theta$. That is why the linear Kalman filter is not enough and we need the extended version (Section 7).

---

## 3. Sensor models

### 3.1 Wheel encoders

Each encoder measures its wheel's angular velocity with additive, zero-mean, white Gaussian noise. The two noises are independent:

$$
\tilde{\dot\varphi}_R = \dot\varphi_R + n_R, \qquad
\tilde{\dot\varphi}_L = \dot\varphi_L + n_L, \qquad
n_R, n_L \sim \mathcal N(0, \sigma_\varphi^2) \text{ i.i.d.}
$$

*In the code:* [noise added to the two wheels](turtle_estimation/sensors.py#L97).

The node converts the noisy wheel speeds into a noisy input $\tilde{\mathbf u} = J\,\tilde{\boldsymbol{\dot\varphi}}$. Since $J$ is linear, the noise on $\tilde{\mathbf u}$ is Gaussian with covariance (by the lemma of Section 5.2)

$$
\Sigma_u = J \,(\sigma_\varphi^2 I_2)\, J^\top = \sigma_\varphi^2 J J^\top
= \sigma_\varphi^2 r^2
\begin{bmatrix} \tfrac12 & 0 \\[2pt] 0 & \tfrac{2}{b^2} \end{bmatrix}.
$$

Equal noise on the two wheels makes the off-diagonal terms cancel, so the errors on $v$ and $\omega$ are **uncorrelated**. With the default parameters ($r = 0.1$, $b = 0.5$, $\sigma_\varphi = 1\ \text{rad/s}$):

$$
\sigma_v = \frac{r\,\sigma_\varphi}{\sqrt 2} \approx 0.071\ \text{units/s},
\qquad
\sigma_\omega = \frac{\sqrt 2\, r\,\sigma_\varphi}{b} \approx 0.28\ \text{rad/s}.
$$

The heading noise is relatively large. This is realistic: a small difference between the two wheels gives a large rotation error when the wheels are close together (small $b$).

This $\Sigma_u$ is computed once ([`self.velocity_cov`](turtle_estimation/sensors.py#L40)), published with every `/sensors/velocity` message ([`Sensors.publish_velocity()`](turtle_estimation/sensors.py#L101-L108)), and the EKF uses it directly ([`Estimator.on_velocity()`](../estimation_core/estimation_core/estimator.py#L73-L79)).

### 3.2 Absolute pose sensor

At $f_z = 5$ Hz (`pose_rate`), the sensor measures the full pose with independent Gaussian noise:

$$
\mathbf z_k = \mathbf x_k + \mathbf w_k, \qquad
\mathbf w_k \sim \mathcal N(\mathbf 0, R), \qquad
R = \operatorname{diag}(\sigma_p^2,\ \sigma_p^2,\ \sigma_\theta^2),
$$

with $\sigma_p = 0.15$ (`position_std`) and $\sigma_\theta = 0.08$ rad (`heading_std`). The measurement model is linear, with $H = I_3$.

*In the code:* the class [`GPS`](turtle_estimation/gps.py#L5-L28) (plain Python, no ROS): $R$ at [line 12](turtle_estimation/gps.py#L12), the rate limit at [lines 20–26](turtle_estimation/gps.py#L20-L26), the noise at [line 28](turtle_estimation/gps.py#L28). The node publishes its readings in [`Sensors.publish_gps()`](turtle_estimation/sensors.py#L110-L117).

> **Key difference.** The encoder noise enters the state through an integral, so it *accumulates*. The pose sensor noise is fresh at every reading, so it is *bounded* but large. A filter can combine the best of both.

---

## 4. Dead reckoning: why odometry drifts

**Dead reckoning** means estimating the pose by integrating the velocities only, starting from a known initial pose. It is the dashed yellow path in the tracer window (`/sensors/odometry`), computed in [`Sensors.on_pose()`](turtle_estimation/sensors.py#L66-L74). The code reuses the EKF class and calls only its prediction step.

### 4.1 Propagation of the mean

$$
\hat{\mathbf x}_k = f(\hat{\mathbf x}_{k-1}, \tilde{\mathbf u}_k), \qquad \hat{\mathbf x}_0 = \mathbf x_0 .
$$

### 4.2 Propagation of the uncertainty

Linearising $f$ (derivation in Section 7.1) gives the error dynamics

$$
\delta\mathbf x_k \approx F_k\,\delta\mathbf x_{k-1} + G_k\,\delta\mathbf u_k,
\qquad \delta\mathbf x = \mathbf x - \hat{\mathbf x},
$$

with the Jacobians

$$
F_k = \frac{\partial f}{\partial \mathbf x} =
\begin{bmatrix}
1 & 0 & -v_k\sin\theta\,\Delta t \\
0 & 1 & \phantom{-}v_k\cos\theta\,\Delta t \\
0 & 0 & 1
\end{bmatrix},
\qquad
G_k = \frac{\partial f}{\partial \mathbf u} =
\begin{bmatrix}
\cos\theta\,\Delta t & 0 \\
\sin\theta\,\Delta t & 0 \\
0 & \Delta t
\end{bmatrix},
$$

and therefore (Section 5.3)

$$
P_k = F_k P_{k-1} F_k^\top + G_k \Sigma_u G_k^\top, \qquad P_0 = 0 .
$$

*In the code:* the initial pose with $P_0 = 0$ is set at [lines 69–70](turtle_estimation/sensors.py#L69-L70); the covariance recursion is [line 134 of `filters.py`](../estimation_core/estimation_core/filters.py#L134), with $q = 0$.

Nothing ever makes $P$ smaller: **the uncertainty grows without bound**.

### 4.3 How fast?

The heading error is a sum of independent increments, each equal to the yaw-rate noise times $\Delta t$: a **random walk**.

$$
\operatorname{Var}[\delta\theta_k] = k\,\sigma_\omega^2\,\Delta t^2
\quad\Longrightarrow\quad
\sigma_\theta(t) = \sigma_\omega\sqrt{\Delta t\, t}\ \propto\ \sqrt t
\qquad (t = k\,\Delta t).
$$

With our numbers, $\sigma_\omega\sqrt{\Delta t} \approx 0.036\ \text{rad}/\sqrt{\text s}$, so after 45 s the heading uncertainty is already about $0.24$ rad ($14^\circ$).

A heading error turns into a position error, because the robot travels in the wrong direction. At speed $v$, the lateral error grows as $\dot{\delta y}_\perp \approx v\,\delta\theta$, i.e. it is the *integral* of a random walk, and it grows faster:

$$
\sigma_\perp(t) \sim v\,\sigma_\omega \sqrt{\Delta t}\ t^{3/2}.
$$

This is why odometry is excellent over a few seconds and useless over minutes. Note the factor $\sqrt{\Delta t}$: in this model the drift depends on the sampling rate. Section 9.1 explains why, and what it means physically.

> **Modelling remark.** Real encoders also have systematic errors (wrong wheel radius, slip) that give a *bias*, which grows even faster ($\propto t$ in heading). This lab models only the white-noise part.

---

## 5. Foundations: deriving the Kalman filter

This section derives, from first principles, every equation the filters use. The only tools are expectation, linearity and one minimisation.

### 5.1 Representing uncertainty with a Gaussian

We describe our knowledge of the state with a Gaussian distribution, characterised by two quantities:

$$
\hat{\mathbf x} = \mathbb E[\mathbf x] \quad (\text{estimate}),
\qquad
P = \mathbb E\big[(\mathbf x - \hat{\mathbf x})(\mathbf x - \hat{\mathbf x})^\top\big] \quad (\text{covariance}).
$$

Call $\mathbf e = \mathbf x - \hat{\mathbf x}$ the **estimation error**. Then $P = \mathbb E[\mathbf e\mathbf e^\top]$ is the covariance of the error. It tells us how wrong we expect to be, in every direction of the state space (Section 8 explains how to read it).

Why Gaussians? Because (i) a linear function of Gaussian variables is still Gaussian, so the representation is *closed* under the operations we need; (ii) by the central limit theorem, many small independent errors add up to a Gaussian; (iii) for linear systems with Gaussian noise the Kalman filter is the *optimal* estimator, not just a good one.

### 5.2 Lemma: covariance of a linear transformation

If $\mathbf y = A\mathbf x + \mathbf c$, with $A$ a constant matrix and $\mathbf c$ a constant vector, then

$$
\operatorname{Cov}[\mathbf y] = A\,\operatorname{Cov}[\mathbf x]\,A^\top .
$$

*Proof.* $\mathbb E[\mathbf y] = A\,\mathbb E[\mathbf x] + \mathbf c$, so $\mathbf y - \mathbb E[\mathbf y] = A(\mathbf x - \mathbb E[\mathbf x])$ and

$$
\operatorname{Cov}[\mathbf y]
= \mathbb E\big[A(\mathbf x - \mathbb E\mathbf x)(\mathbf x - \mathbb E\mathbf x)^\top A^\top\big]
= A\,\operatorname{Cov}[\mathbf x]\,A^\top. \qquad\blacksquare
$$

Every "sandwich" $A P A^\top$ in these notes is this lemma: we already used it for $\Sigma_u = J(\sigma_\varphi^2 I)J^\top$. Two consequences:

- if $\mathbf x$ and $\mathbf n$ are **independent**, $\operatorname{Cov}[A\mathbf x + B\mathbf n] = A\,\operatorname{Cov}[\mathbf x]A^\top + B\,\operatorname{Cov}[\mathbf n]B^\top$, because the cross terms $\mathbb E[\mathbf x\mathbf n^\top]$ vanish;
- dimensions always match: if $A$ is $m\times n$ and $P$ is $n\times n$, then $APA^\top$ is $m\times m$.

### 5.3 Prediction step

**Model.** A linear system driven by noise:

$$
\mathbf x_k = F\,\mathbf x_{k-1} + G\,\mathbf u_k + \mathbf n_k,
\qquad \mathbf n_k \sim \mathcal N(\mathbf 0, Q),
$$

where $\mathbf n_k$ is independent of the current error.

**Mean.** Take the expectation of both sides; the noise has zero mean:

$$
\hat{\mathbf x}_{k|k-1} = F\,\hat{\mathbf x}_{k-1} + G\,\mathbf u_k .
$$

The notation $k|k-1$ reads "at time $k$, given the measurements up to $k-1$": a *prior*, before the new measurement is used.

**Covariance.** Subtract the two equations to get the error dynamics:

$$
\mathbf e_{k|k-1} = \mathbf x_k - \hat{\mathbf x}_{k|k-1} = F\,\mathbf e_{k-1} + \mathbf n_k .
$$

The known input $G\mathbf u_k$ cancels: it moves the estimate and the truth by the same amount. Applying the lemma, with $\mathbf e_{k-1}$ and $\mathbf n_k$ independent:

$$
\boxed{\ P_{k|k-1} = F\,P_{k-1}\,F^\top + Q\ }
$$

*In the code:* [KF](../estimation_core/estimation_core/filters.py#L83), [EKF](../estimation_core/estimation_core/filters.py#L134).

Two terms with clear meanings: $FPF^\top$ is the *old* uncertainty transported (and stretched) by the dynamics; $Q$ is the *new* uncertainty injected during the step. Since $Q \succeq 0$, prediction can only increase the uncertainty.

If the input itself is noisy ($\tilde{\mathbf u} = \mathbf u + \delta\mathbf u$, $\delta\mathbf u \sim \mathcal N(0,\Sigma_u)$), the error gains a term $G\,\delta\mathbf u$ and the lemma gives $Q = G\Sigma_u G^\top$. This is exactly the dead-reckoning covariance of Section 4.2.

### 5.4 Correction step

**Model.** A linear measurement with independent noise:

$$
\mathbf z_k = H\,\mathbf x_k + \mathbf w_k, \qquad \mathbf w_k \sim \mathcal N(\mathbf 0, R).
$$

We want to combine the prior $(\hat{\mathbf x}_{k|k-1}, P_{k|k-1})$ with $\mathbf z_k$. We derive the result in two independent ways that lead to the same equations.

#### Derivation A: best linear correction

Look for an update that is *linear* in the measurement and corrects the prior by an amount proportional to the **innovation** $\boldsymbol\nu = \mathbf z - H\hat{\mathbf x}_{k|k-1}$ (what we measured minus what we expected to measure):

$$
\hat{\mathbf x}_k = \hat{\mathbf x}_{k|k-1} + K\,(\mathbf z_k - H\hat{\mathbf x}_{k|k-1}).
$$

The gain $K$ is still free. Write the new error, substituting $\mathbf z_k = H\mathbf x_k + \mathbf w_k$:

$$
\mathbf e_k = \mathbf x_k - \hat{\mathbf x}_k = (I - KH)\,\mathbf e_{k|k-1} - K\,\mathbf w_k .
$$

The prior error and the measurement noise are independent, so by the lemma

$$
\boxed{\ P_k = (I - KH)\,P_{k|k-1}\,(I - KH)^\top + K R K^\top\ }
\qquad (\text{Joseph form, valid for any } K).
$$

Now choose the $K$ that minimises the **mean squared error** $\mathbb E[\|\mathbf e_k\|^2] = \operatorname{tr}(P_k)$. Expanding, with $P^- = P_{k|k-1}$:

$$
\operatorname{tr}(P_k) = \operatorname{tr}(P^-) - 2\operatorname{tr}(K H P^-) + \operatorname{tr}\big(K (H P^- H^\top + R) K^\top\big).
$$

Using $\partial \operatorname{tr}(KA)/\partial K = A^\top$ and $\partial\operatorname{tr}(KSK^\top)/\partial K = 2KS$ (for symmetric $S$), and setting the derivative to zero:

$$
-2\,P^- H^\top + 2\,K\,(H P^- H^\top + R) = 0 .
$$

Define the **innovation covariance** $S = HP^-H^\top + R$. The optimal gain is

$$
\boxed{\ K = P^- H^\top S^{-1}\ }
$$

Substituting it back into the Joseph form, the last two terms simplify ($K S K^\top = K H P^-$) and we get the short form

$$
P_k = (I - KH)\,P^- .
$$

#### Derivation B: conditioning a joint Gaussian

The prior state and the measurement are jointly Gaussian. Their means and covariances follow from the lemma:

$$
\begin{bmatrix} \mathbf x \\ \mathbf z \end{bmatrix}
\sim \mathcal N\!\left(
\begin{bmatrix} \hat{\mathbf x}^- \\ H\hat{\mathbf x}^- \end{bmatrix},
\begin{bmatrix} P^- & P^- H^\top \\ H P^- & H P^- H^\top + R \end{bmatrix}
\right).
$$

For a joint Gaussian, the distribution of $\mathbf x$ *given* the observed value of $\mathbf z$ is Gaussian with

$$
\mathbb E[\mathbf x \mid \mathbf z] = \hat{\mathbf x}^- + \Sigma_{xz}\Sigma_{zz}^{-1}(\mathbf z - H\hat{\mathbf x}^-),
\qquad
\operatorname{Cov}[\mathbf x\mid\mathbf z] = P^- - \Sigma_{xz}\Sigma_{zz}^{-1}\Sigma_{zx}.
$$

With $\Sigma_{xz} = P^-H^\top$ and $\Sigma_{zz} = S$, this is exactly $K = P^-H^\top S^{-1}$ and $P = P^- - KHP^-$. The Kalman update is **Bayes' rule** applied to Gaussians. Derivation A shows it is also the best *linear* estimator even when the noise is not Gaussian.

#### Summary and interpretation

$$
\boxed{
\begin{aligned}
\boldsymbol\nu_k &= \mathbf z_k - H\hat{\mathbf x}_{k|k-1}
&& \text{innovation} \\
S_k &= H P_{k|k-1} H^\top + R
&& \text{innovation covariance} \\
K_k &= P_{k|k-1} H^\top S_k^{-1}
&& \text{Kalman gain} \\
\hat{\mathbf x}_k &= \hat{\mathbf x}_{k|k-1} + K_k \boldsymbol\nu_k
&& \text{posterior estimate} \\
P_k &= (I - K_k H) P_{k|k-1} (I - K_k H)^\top + K_k R K_k^\top
&& \text{posterior covariance}
\end{aligned}}
$$

*In the code:* all five lines are in [`correct()`](../estimation_core/estimation_core/filters.py#L14-L37), shared by both filters: [innovation](../estimation_core/estimation_core/filters.py#L21), [$S$](../estimation_core/estimation_core/filters.py#L26), [$K$](../estimation_core/estimation_core/filters.py#L31), [estimate](../estimation_core/estimation_core/filters.py#L33), [covariance](../estimation_core/estimation_core/filters.py#L35-L36).

In the scalar case with $H = 1$:

$$
K = \frac{P^-}{P^- + R}, \qquad
\hat x = (1-K)\,\hat x^- + K\,z, \qquad
\frac{1}{P} = \frac{1}{P^-} + \frac{1}{R}.
$$

The estimate is a **weighted average** of prediction and measurement, each weighted by the inverse of its variance. The information ($1/P$) of the two sources simply adds up, so the posterior is always more certain than either source alone. If the prediction is uncertain ($P^- \gg R$), $K\to 1$ and we trust the measurement; if it is precise ($P^- \ll R$), $K\to 0$ and we mostly ignore it.

**Why the code uses the Joseph form.** The short form $(I-KH)P^-$ is correct only for the exact optimal $K$. With rounding errors it can lose symmetry or even become non-positive-definite. The Joseph form is a sum of two "sandwiches", each positive semi-definite by construction, so it stays valid.

**Inverting $S$.** The code computes $K = P^-H^\top S^{-1}$ literally, with `np.linalg.inv` ([line 31](../estimation_core/estimation_core/filters.py#L31)): $S$ is only 2×2 or 3×3. For large or badly conditioned systems, solve the linear system $S\,K^\top = H\,P^-$ with `np.linalg.solve` instead: cheaper and more accurate.

---

## 6. Linear Kalman Filter (`kf`)

Lecture 1. The robot moves along a straight line, back and forth (Section 10.1), and we use a filter that ignores the robot kinematics: the motion is linear, so a linear model is enough.

### 6.1 Constant-velocity model and its derivation

State $\mathbf x = [x,\ y,\ v_x,\ v_y]^\top$ ($n = 4$). Assume that during one step the robot undergoes an unknown, constant acceleration $\mathbf a_k$. Elementary kinematics gives

$$
\mathbf p_k = \mathbf p_{k-1} + \mathbf v_{k-1}\Delta t + \tfrac12 \mathbf a_k \Delta t^2,
\qquad
\mathbf v_k = \mathbf v_{k-1} + \mathbf a_k \Delta t,
$$

which in matrix form is

$$
\mathbf x_k = F\mathbf x_{k-1} + B\,\mathbf a_k,
\qquad
F = \begin{bmatrix} I_2 & \Delta t\, I_2 \\ 0 & I_2 \end{bmatrix}_{4\times4},
\qquad
B = \begin{bmatrix} \tfrac{\Delta t^2}{2} I_2 \\[2pt] \Delta t\, I_2 \end{bmatrix}_{4\times2}.
$$

We do not know $\mathbf a_k$: we model it as noise, $\mathbf a_k \sim \mathcal N(0, \sigma_a^2 I_2)$ with $\sigma_a$ = `process_std` = 2.0. By the lemma, the process noise covariance is

$$
Q = \sigma_a^2\, B B^\top
= \sigma_a^2
\begin{bmatrix} \tfrac{\Delta t^4}{4} I_2 & \tfrac{\Delta t^3}{2} I_2 \\[2pt] \tfrac{\Delta t^3}{2} I_2 & \Delta t^2 I_2 \end{bmatrix}.
$$

$Q$ is not diagonal: the same acceleration changes both position and velocity, so their errors are **correlated**.

*In the code:* [`LinearKF.predict_constant_velocity()`](../estimation_core/estimation_core/filters.py#L69-L83): [$F$](../estimation_core/estimation_core/filters.py#L71-L74), [$B$](../estimation_core/estimation_core/filters.py#L76-L79), [$Q$ and the covariance update](../estimation_core/estimation_core/filters.py#L82-L83).

### 6.2 Prediction and correction

**Prediction** at every velocity message. There is no known input ($G\mathbf u = 0$), and the measured wheel speeds are *not* used; the message only advances time:

$$
\hat{\mathbf x}_{k|k-1} = F\hat{\mathbf x}_{k-1}, \qquad
P_{k|k-1} = F P_{k-1} F^\top + Q .
$$

**Correction** at every pose measurement, with the equations of Section 5.4. Only $x, y$ are used ($m = 2$), so

$$
H = \begin{bmatrix} I_2 & 0_{2\times2} \end{bmatrix}_{2\times4},
\qquad R = \sigma_p^2 I_2 .
$$

*In the code:* [`LinearKF.update()`](../estimation_core/estimation_core/filters.py#L94-L100), with $H$ at [lines 96–97](../estimation_core/estimation_core/filters.py#L96-L97).

The velocity is never measured, yet it is estimated. It becomes observable through the off-diagonal blocks of $P$, which the correction uses to turn position innovations into velocity corrections.

The model is linear, so the KF is optimal *for that model*. On the straight line of lecture 1 the model fits well: the real acceleration is smooth and small, and the white-noise acceleration covers it.

**Tuning $\sigma_a$.** On the lecture 1 trajectory (45 s, $f_z$ = 5 Hz, $\sigma_p$ = 0.15):

| $\sigma_a$ (per step) | 0.4 | 0.8 | 2.0 | 6.0 | 20 |
|---|---|---|---|---|---|
| RMS position error | 0.38 | 0.21 | **0.15** | 0.18 | 0.24 |

If $\sigma_a$ is too small, the filter believes the velocity is almost constant. It lags behind each change of direction. If it is too large, the filter trusts each measurement and just follows the noise (the sensor alone gives $\sqrt2\,\sigma_p$ = 0.21). The value is large because it is drawn *per step* at 62.5 Hz (Section 9.1).

### 6.3 Adding the wheel encoders, still linear

"Optimal" means optimal *for the model and the data used*. The KF above uses the GPS only, so it cannot do much better than averaging a few noisy readings. On the straight line the heading is a known constant $\theta_0$, so the measured forward speed $v_k$ enters the model **linearly** as an input:

$$
\mathbf p_k = \mathbf p_{k-1} + \mathbf d\, v_k\, \Delta t, \qquad \mathbf v_k = \mathbf d\, v_k, \qquad \mathbf d = \begin{bmatrix}\cos\theta_0 \\ \sin\theta_0\end{bmatrix},
$$

that is $\mathbf x_k = F\mathbf x_{k-1} + G v_k$ with $F = \operatorname{diag}(1, 1, 0, 0)$ and $G = [\mathbf d\,\Delta t;\ \mathbf d]$. The encoder noise enters as $Q = \sigma_v^2 G G^\top + q^2\Delta t\,\operatorname{diag}(1,1,0,0)$, exactly like $G\Sigma_u G^\top$ in the EKF. *In the code:* [`LinearKF.predict_with_encoders()`](../estimation_core/estimation_core/filters.py#L85-L92), enabled by `kf.sensors: both` or `encoders` ( `kf.heading` = $\theta_0$). The parameter `sensors` (`both`, `gps`, `encoders`) exists for the EKF too: `encoders` alone gives dead reckoning, `gps` alone a filter that must guess the velocity.

| KF variant (straight line, 40 s) | RMS position error |
|---|---|
| GPS only, constant velocity ($\sigma_a = 2$) | 0.15 |
| GPS + encoders as input | **0.04** |

Same linear filter, same GPS: the gain comes from the extra information, not from the structure of the filter. This is also why the EKF of lecture 2 beats the GPS-only KF.

**Limits.** The model knows nothing about heading or wheels. On a figure eight the velocity vector rotates all the time, which this model can only explain as large random accelerations. That is the motivation for the EKF of lecture 2.

---

## 7. Extended Kalman Filter (`ekf`)

### 7.1 Derivation by linearisation

The unicycle model $\mathbf x_k = f(\mathbf x_{k-1}, \mathbf u_k)$ is nonlinear, so the derivations of Section 5 do not apply directly: a nonlinear function of a Gaussian is not Gaussian. The EKF approximates $f$ with its first-order Taylor expansion around the current estimate $(\hat{\mathbf x}_{k-1}, \tilde{\mathbf u}_k)$:

$$
f(\mathbf x, \mathbf u) \approx
f(\hat{\mathbf x}_{k-1}, \tilde{\mathbf u}_k)
+ F_k\,(\mathbf x - \hat{\mathbf x}_{k-1})
+ G_k\,(\mathbf u - \tilde{\mathbf u}_k),
\qquad
F_k = \left.\frac{\partial f}{\partial\mathbf x}\right|_{\hat{\mathbf x},\tilde{\mathbf u}},
\quad
G_k = \left.\frac{\partial f}{\partial\mathbf u}\right|_{\hat{\mathbf x},\tilde{\mathbf u}}.
$$

Within this approximation the system *is* linear, and Section 5 applies:

- **mean**: take the expectation; the linear terms have zero mean, so $\hat{\mathbf x}_{k|k-1} \approx f(\hat{\mathbf x}_{k-1}, \tilde{\mathbf u}_k)$. The mean is propagated through the *true nonlinear* model;
- **covariance**: the error obeys $\mathbf e_{k|k-1} \approx F_k\mathbf e_{k-1} + G_k\,\delta\mathbf u_k$, so $P_{k|k-1} = F_kP_{k-1}F_k^\top + G_k\Sigma_uG_k^\top$.

**Computing the Jacobians.** Differentiate each row of $f$ (Section 2.3):

| | $\partial/\partial x$ | $\partial/\partial y$ | $\partial/\partial\theta$ | $\partial/\partial v$ | $\partial/\partial\omega$ |
|---|---|---|---|---|---|
| $x + v\cos\theta\,\Delta t$ | 1 | 0 | $-v\sin\theta\,\Delta t$ | $\cos\theta\,\Delta t$ | 0 |
| $y + v\sin\theta\,\Delta t$ | 0 | 1 | $v\cos\theta\,\Delta t$ | $\sin\theta\,\Delta t$ | 0 |
| $\theta + \omega\Delta t$ | 0 | 0 | 1 | 0 | $\Delta t$ |

The first three columns form $F_k$ (3×3), the last two $G_k$ (3×2), as written in Section 4.2. *In the code:* [$F_k$](../estimation_core/estimation_core/filters.py#L122-L124), [$G_k$](../estimation_core/estimation_core/filters.py#L126-L128).

**Physical meaning of the key entry.** $F_{0,2} = -v\sin\theta\,\Delta t$ says that a heading error $\delta\theta$ produces, in one step, a position error $v\Delta t\,\delta\theta$ perpendicular to the direction of motion. This entry is what creates the correlation between heading and position in $P$. Through that correlation, a position innovation also corrects the heading: the filter could estimate $\theta$ even from position-only measurements (as in Exercise 5), as long as the robot moves ($v \neq 0$).

**What the approximation neglects.** The second-order terms of the expansion, roughly $\tfrac12 v\Delta t\,\delta\theta^2$. They are negligible as long as the heading uncertainty is small (a few degrees). With large heading uncertainty the true distribution of the position becomes banana-shaped, and the EKF's ellipse no longer describes it well. Here the 5 Hz corrections keep $\sigma_\theta$ around $2^\circ$ (Section 9.3), well inside the valid range.

### 7.2 Prediction step (62.5 Hz)

$$
\boxed{
\begin{aligned}
\hat{\mathbf x}_{k|k-1} &= f(\hat{\mathbf x}_{k-1}, \tilde{\mathbf u}_k) \\
P_{k|k-1} &= F_k P_{k-1} F_k^\top + G_k \Sigma_u G_k^\top + q^2\,\Delta t\, I_3
\end{aligned}}
$$

This is exactly dead reckoning, plus a small extra term $q^2\Delta t\,I_3$ ($q$ = `process_std` = 0.02). That term accounts for everything the model does not capture: discretisation error, timing jitter, the neglected second-order terms. Without it the filter would become over-confident. Its form ($\propto\Delta t$) is explained in Section 9.1.

*In the code:* [`UnicycleEKF.predict()`](../estimation_core/estimation_core/filters.py#L117-L134), called by [`Estimator.on_velocity()`](../estimation_core/estimation_core/estimator.py#L63-L80) at every velocity message.

### 7.3 Correction step (5 Hz)

The equations of Section 5.4, with $H = I_3$ and $R = \operatorname{diag}(\sigma_p^2, \sigma_p^2, \sigma_\theta^2)$. *In the code:* [`UnicycleEKF.update()`](../estimation_core/estimation_core/filters.py#L136-L141), called by [`Estimator.on_pose()`](../estimation_core/estimation_core/estimator.py#L82-L91). Here the measurement model is already linear, so the correction involves no approximation. For a nonlinear sensor $\mathbf z = h(\mathbf x) + \mathbf w$ one would linearise in the same way: $\boldsymbol\nu = \mathbf z - h(\hat{\mathbf x}^-)$ and $H = \partial h/\partial \mathbf x$ (see Exercise 5).

**Angle wrapping.** Headings are periodic. If $\hat\theta = 3.13$ and $z_\theta = -3.13$, the plain innovation is $-6.26$ rad, while the true difference is $+0.02$ rad. The heading component of the innovation is therefore wrapped:

$$
\operatorname{wrap}(\alpha) = \big((\alpha + \pi) \bmod 2\pi\big) - \pi \in [-\pi, \pi).
$$

*In the code:* [`wrap()`](../estimation_core/estimation_core/filters.py#L9-L11), applied to the innovation at [lines 22–24](../estimation_core/estimation_core/filters.py#L22-L24).

**Initialisation.** The filter starts from the same initial pose as dead reckoning: the first `/sensors/odometry` message, with its covariance (plus a small floor, $10^{-4}$). In turtlesim this is the known start pose, so truth, odometry and estimates start at the same point; on the LIMO it is the start of the wheel odometry in the wall frame. The alternative, $\hat{\mathbf x}_0 = \mathbf z_0$ from the first GPS reading, would start the estimate with that reading's error. *In the code:* [`Estimator.on_start_pose()`](../estimation_core/estimation_core/estimator.py#L44-L61).

---

## 8. Covariances: what they mean and their dimensions

### 8.1 Reading a covariance matrix

For the EKF state $[x, y, \theta]^\top$:

$$
P =
\begin{bmatrix}
\sigma_x^2 & \rho_{xy}\sigma_x\sigma_y & \rho_{x\theta}\sigma_x\sigma_\theta \\
\rho_{xy}\sigma_x\sigma_y & \sigma_y^2 & \rho_{y\theta}\sigma_y\sigma_\theta \\
\rho_{x\theta}\sigma_x\sigma_\theta & \rho_{y\theta}\sigma_y\sigma_\theta & \sigma_\theta^2
\end{bmatrix}.
$$

- **Diagonal**: the variances. $\sqrt{P_{ii}}$ is the standard deviation of the error on that component, in its own units.
- **Off-diagonal**: covariances. $\rho_{ij} = P_{ij}/\sqrt{P_{ii}P_{jj}} \in [-1, 1]$ is the correlation: how much knowing the error on $i$ tells us about the error on $j$.
- **Units**: each entry has the units of the product of the two components: $P_{xx}$ in units², $P_{\theta\theta}$ in rad², $P_{x\theta}$ in units·rad. This is a quick sanity check on any formula.
- **Geometry**: the set $\{\mathbf e : \mathbf e^\top P^{-1}\mathbf e = 1\}$ is the *1-σ ellipsoid*. Its axes are the eigenvectors of $P$ and their lengths are the square roots of the eigenvalues. For the position block $P_{xy}$ this is the uncertainty ellipse you would draw around the robot.
- **Properties**: $P$ is symmetric and positive semi-definite. An eigenvalue of zero means a direction known exactly; a very large one means a direction we know nothing about.

**Typical structure in this lab.** While the robot moves along $x$, a heading error causes an error along $y$. So $P_{y\theta}$ grows and the position ellipse becomes elongated *across* the direction of motion. The odometry ellipse grows without bound. The EKF ellipse stays small, because every correction shrinks it.

**ROS convention.** ROS messages carry a 6×6 covariance over $(x, y, z, \text{roll}, \text{pitch}, \text{yaw})$, flattened row by row into 36 numbers. In a 2-D problem, $z$, roll and pitch are not estimated: the code fills them with $10^6$, the conventional way to say "unknown". The 3×3 block of $(x, y, \text{yaw})$ sits at rows/columns $0, 1, 5$, which is what [`block_from_6x6()`](../estimation_core/estimation_core/ros_utils.py#L42-L46) extracts (reading $R$) and [`covariance_6x6()`](../estimation_core/estimation_core/ros_utils.py#L32-L38) inserts, filling the rest with $10^6$ (publishing $P$).

### 8.2 The covariances of the filter

| Matrix | Covariance of | Origin | Role |
|---|---|---|---|
| $P_{k\mid k-1}$ | prior error $\mathbf x_k - \hat{\mathbf x}_{k\mid k-1}$ | prediction | uncertainty before the measurement |
| $P_k$ | posterior error $\mathbf x_k - \hat{\mathbf x}_k$ | correction | uncertainty after the measurement |
| $Q$ | process noise | model of what dynamics do not explain | added at every prediction |
| $\Sigma_u$ | input noise $\delta\mathbf u$ | encoder model, $\sigma_\varphi^2 JJ^\top$ | enters through $G\Sigma_uG^\top$ |
| $R$ | measurement noise $\mathbf w$ | sensor datasheet / calibration | weight of each measurement |
| $S$ | innovation $\boldsymbol\nu$ | $HP^-H^\top + R$ | expected size of the surprise |

$S$ is worth a remark: it predicts how large the innovation should be. If the observed innovations are systematically larger than $\sqrt{S}$, the filter is over-confident (Q or R too small).

### 8.3 Dimensions

Let $n$ be the state dimension, $m$ the measurement dimension and $p$ the input (or process noise) dimension.

| Quantity | General | KF ($n=4$, $m=2$, $p=2$) | EKF ($n=3$, $m=3$, $p=2$) |
|---|---|---|---|
| $\hat{\mathbf x}$ | $n\times1$ | $4\times1$ | $3\times1$ |
| $P$, $Q$ | $n\times n$ | $4\times4$ | $3\times3$ |
| $F$ | $n\times n$ | $4\times4$ | $3\times3$ |
| $B$ / $G$ | $n\times p$ | $4\times2$ | $3\times2$ |
| $\Sigma_u$ / $\sigma_a^2 I$ | $p\times p$ | $2\times2$ | $2\times2$ |
| $\mathbf z$, $\boldsymbol\nu$ | $m\times1$ | $2\times1$ | $3\times1$ |
| $H$ | $m\times n$ | $2\times4$ | $3\times3$ |
| $R$, $S$ | $m\times m$ | $2\times2$ | $3\times3$ |
| $K$ | $n\times m$ | $4\times2$ | $3\times3$ |

Checking dimensions is the fastest way to catch errors: $K = P H^\top S^{-1}$ is $(n\times n)(n\times m)(m\times m) = n\times m$, so $K\boldsymbol\nu$ is $n\times1$ like the state it corrects. Each entry of $K$ converts a measurement unit into a state unit. For example, the KF entry relating a position innovation to $v_x$ has units of 1/s.

---

## 9. Update rates and timing

The system mixes three different rates:

| Process | Rate | Period |
|---|---|---|
| turtlesim integration, encoder readings, EKF prediction | 62.5 Hz | $\Delta t = 16$ ms |
| absolute pose sensor, EKF correction | $f_z$ = 5 Hz | $T = 200$ ms |
| tracer drawing | redraw every `refresh_period` (0.05 s) | — |

So between two corrections the filter runs $T/\Delta t = 12.5$ predictions on average. This section explains what each rate controls.

### 9.1 Discretising noise: why $\Delta t$ matters

A physical noise source is described in **continuous time** by its power spectral density $S_c$. For example, a rate sensor's *angle random walk* is quoted in rad/$\sqrt{\text s}$. When we sample it at period $\Delta t$, two cases arise.

**Noise integrated over the step** (process noise). A continuous white noise of density $S_c$ integrated over $\Delta t$ gives a random increment of variance $S_c\,\Delta t$. That is why the EKF adds $q^2\Delta t\,I_3$ ([filters.py line 133](../estimation_core/estimation_core/filters.py#L133)): with $q^2$ as a density, the total uncertainty added per second is $q^2$, *independently of the rate*. Running the filter twice as fast adds two increments of half the variance: same result.

**Noise on a sampled rate measurement** (our encoders). A sensor that averages a white noise of density $S_c$ over $\Delta t$ returns a reading with variance $\sigma^2 = S_c/\Delta t$. Faster sampling gives noisier individual readings, but the noise averages out when integrated. Plugging this into Section 4.3:

$$
\sigma_\theta^2(t) = \sigma_\omega^2\,\Delta t\, t = S_c\, t,
$$

which is again rate-independent: the drift depends only on the physical sensor.

**What this lab does.** The simulator draws the encoder noise with a *fixed* standard deviation $\sigma_\varphi$ per sample ([sensors.py line 97](turtle_estimation/sensors.py#L97)), whatever $\Delta t$ is. This is equivalent to a sensor with density $S_c = \sigma_\omega^2\Delta t$, which depends on the rate. With turtlesim's fixed $\Delta t = 16$ ms:

$$
\sqrt{S_c} = \sigma_\omega\sqrt{\Delta t} \approx 0.036\ \text{rad}/\sqrt{\text s}.
$$

If the simulation ran at twice the rate, the odometry would drift $\sqrt2$ times less. To make the model rate-independent, specify the noise as a density and draw $\sigma = \sqrt{S_c/\Delta t}$ at each sample.

**Same issue in the KF.** The constant-velocity model draws one random acceleration of standard deviation $\sigma_a$ *per step* ([filters.py line 82](../estimation_core/estimation_core/filters.py#L82)) (hence "per step" in `params.yaml`). Halving $\Delta t$ changes the model, not just its resolution. The continuous-time alternative (*white-noise acceleration* model) uses $Q = S_a\begin{bmatrix}\Delta t^3/3 & \Delta t^2/2 \\ \Delta t^2/2 & \Delta t\end{bmatrix}\otimes I_2$, which is consistent at every rate.

### 9.2 Multi-rate fusion with timestamps

The two sensors are neither equally fast nor synchronised. The filter handles this because every message carries a **timestamp**, and the filter keeps the time $t_{\text{last}}$ of its estimate:

- a **velocity** message at time $t$ triggers a prediction over $\Delta t = t - t_{\text{last}}$, then sets $t_{\text{last}} = t$ ([`Estimator.on_velocity()`](../estimation_core/estimation_core/estimator.py#L63-L80));
- a **pose** message triggers a correction. For the correction to be exact, the prior must refer to the *same time* as the measurement.

In this lab both are guaranteed by construction: the `sensors` node creates every message from one turtlesim pose with **one shared timestamp**, and publishes the velocity before the pose ([`Sensors.on_pose()`](turtle_estimation/sensors.py#L54-L78): one stamp at [lines 58–62](turtle_estimation/sensors.py#L58-L62), velocity published at [line 65](turtle_estimation/sensors.py#L65), pose at [line 78](turtle_estimation/sensors.py#L78)). So the filter first predicts up to $t$, then corrects at $t$. The prior and the measurement refer to the same instant.

**Which clock?** turtlesim advances its simulation by a fixed 16 ms for every pose it publishes, whatever the real elapsed time. On a loaded computer it runs slower than real time, and stamping messages with the wall clock would make the filters integrate time the turtle never moved (in tests on Jazzy this displaced the odometry by more than 2 units). The `sensors` node therefore counts simulator steps: $t_k = t_0 + k\,\Delta t$ ([lines 58–60](turtle_estimation/sensors.py#L58-L60), parameter `sim_dt`). A real robot has no such problem: its drivers stamp each message with the time it was measured.

In a real robot the sensors have independent clocks and latencies, and three cases must be handled:

1. **Measurement newer than the estimate**: predict up to the measurement time, then correct. This is the normal case.
2. **Measurement older than the estimate** (delayed, e.g. image processing latency): keep a short history of the inputs and measurements, each with the filter state $(\hat{\mathbf x}, P)$ right after it. A late measurement is inserted at its place in time: go back to the stored state just before it, apply it, and re-apply every later event. The result is *exactly* what the filter would have computed had the message arrived on time. This lab does not need it (turtlesim messages always arrive in order), so the estimator does not implement it: see Exercise 8.
3. **Long gap without inputs**: the prediction over a long $\Delta t$ is less accurate (Euler error grows with $\Delta t^2$). The code skips a velocity message with $\Delta t \le 0$ ([estimator.py](../estimation_core/estimation_core/estimator.py#L70-L71)) but does not handle long gaps.

### 9.3 The sawtooth: steady state between corrections

Between corrections, each prediction adds uncertainty. Each correction removes some. After a short transient the uncertainty settles into a periodic **sawtooth**: it rises during the $T = 200$ ms of predictions and drops at every correction.

The steady state can be computed in closed form for a single component, treated as a scalar random walk:

- over one correction period, prediction adds $D = (\sigma^2\Delta t + q^2)\,T$ (the encoder term from Section 4.3 plus the process noise);
- the correction maps $P^-$ to $P^+ = \dfrac{P^- R}{P^- + R}$ (scalar Kalman update);
- at steady state the cycle closes: $P^- = P^+ + D$.

Substituting and simplifying:

$$
P^-(P^- + R) = P^-R + D(P^- + R)
\;\Longrightarrow\;
(P^-)^2 - D\,P^- - D\,R = 0
\;\Longrightarrow\;
\boxed{\ P^- = \frac{D + \sqrt{D^2 + 4DR}}{2}\ }
$$

and $P^+ = P^-R/(P^-+R)$.

With the default parameters:

| Component | $D$ per period | $R$ | $\sigma^-$ (before correction) | $\sigma^+$ (after correction) | Sensor alone $\sqrt R$ |
|---|---|---|---|---|---|
| position $x$ | $9.6\cdot10^{-5}$ | $0.0225$ | 0.039 | 0.038 | 0.15 |
| heading $\theta$ | $3.4\cdot10^{-4}$ | $0.0064$ | 0.041 rad | 0.036 rad | 0.08 rad |

The filter is about **4 times more precise than the position sensor** and twice as precise in heading. For position, this scalar model predicts $\sigma_x\approx0.038$. The full filter reports 0.04–0.05, slightly more, because the scalar model ignores the heading error leaking into position through $F_{0,2}$. The measured RMS error of 0.064 (2-D, i.e. $\approx 0.045$ per axis) confirms the order of magnitude.

### 9.4 How much does a faster pose sensor help?

When predictions are much better than measurements ($D \ll R$, our case), the formula simplifies to

$$
P \approx \sqrt{D R} \;\propto\; \sqrt{T}
\qquad\Longrightarrow\qquad
\sigma \propto T^{1/4} = f_z^{-1/4}.
$$

The improvement from a faster sensor is real but slow. Doubling $f_z$ reduces the error by only $2^{1/4} \approx 1.19$, i.e. 16 %. Computed with the exact formula for position:

| $f_z$ [Hz] | 1 | 2 | 5 | 10 | 20 |
|---|---|---|---|---|---|
| $\sigma_x^+$ | 0.055 | 0.047 | 0.038 | 0.032 | 0.027 |

Intuitively, $n$ measurements per second of variance $R$ average to a variance $R/n$, but the robot moves between them, so only the recent ones are useful. The balance between "more measurements" and "they age" gives the fourth root. The same formula shows the other lever: improving the odometry (smaller $D$) helps as much as improving the sensor (smaller $R$), since only the product $DR$ matters.

### 9.5 The rate of the prediction step

Predicting more often does *not* increase the uncertainty, as long as the noise is modelled consistently (Section 9.1). It mainly reduces the discretisation error of Euler integration, which is $O(\Delta t^2)$ per step and $O(\Delta t)$ overall. At 62.5 Hz with $v = 1$ and $\omega = 0.6$ this error is far below the noise. A practical rule: predict at the rate of the fastest proprioceptive sensor (here the encoders) and always predict up to the timestamp of each exteroceptive measurement before using it.

---

## 10. Test trajectories

### 10.1 Lecture 1: straight line

The pilot [`straight_line`](turtle_estimation/straight_line.py) drives the turtle along its initial heading, never turning, with

$$
s(t) = A \sin(\omega t), \qquad v(t) = A\omega\cos(\omega t), \qquad a(t) = -A\omega^2 \sin(\omega t), \qquad \omega = 2\pi/T_s,
$$

where $s$ is the distance from the start point along the line. With $A = 4$ and $T_s = 20$ s the turtle moves between $x \approx 1.5$ and $9.5$, at most at 1.26 units/s, with accelerations up to 0.39 units/s². A negative $v$ drives it backwards. In each axis the motion is a double integrator $\ddot p = a$, the model of the KF. The pilot is **open loop**: it sends $v(t)$ from the clock and never reads the pose ([`on_timer()`](turtle_estimation/straight_line.py#L29-L40)).

*Note.* turtlesim reports `linear_velocity` as a magnitude, always positive. The `sensors` node recovers the sign from the displacement between consecutive poses ([`read_encoders()`](turtle_estimation/sensors.py#L82-L88)). Otherwise the dead reckoning would keep moving forward while the turtle backs up.

Results (45 s): KF RMS error 0.15 with the GPS only, 0.04 with the encoders as input (Section 6.3), against 0.21 for the raw sensor. Dead reckoning drifts from 0.26 (first half) to 0.45 (second half).

### 10.2 Lecture 2: why a figure eight

On a single circle, the odometry error keeps rotating in the same direction and partly cancels out over each lap. The figure eight alternates left and right turns, so the drift does not cancel and is much easier to see.

### 10.3 Open-loop figure eight

Constant $v$ and $\omega$ give a circle of radius $\rho = v/\omega$ (= 1.67 with the defaults $v = 1$, $\omega = 0.6$). One full circle takes $T_c = 2\pi/\omega$ (= 10.5 s). The pilot sends

$$
\omega_{\text{cmd}}(t) = \begin{cases} +\omega_0 & \lfloor t / T_c \rfloor \text{ even (left circle)} \\ -\omega_0 & \lfloor t / T_c \rfloor \text{ odd (right circle)} \end{cases}
\qquad v_{\text{cmd}} = v,
$$

from the clock only, never reading the pose ([`on_timer()`](turtle_estimation/figure_eight.py#L28-L42)). Both circles pass through the start point, tangent to the initial heading: that is where the eight crosses itself. Being open loop, small timing errors (command latency, turtlesim running slower than real time) make the eight slowly slide across the window. That is fine here: the estimators are compared with the *true* pose, wherever the turtle goes.

---

## 11. Experimental results

Measured over 45 s of figure eight (default parameters, ROS 2 Humble):

| Estimate | RMS position error | Behaviour |
|---|---|---|
| Dead reckoning, first half | 0.23 | grows with time |
| Dead reckoning, second half | 0.45 | grows with time |
| Absolute pose sensor | ≈ 0.21 | constant, noisy |
| **EKF** | **0.06** | constant, smooth |

Over 30 s of circular motion, the mean EKF error in the robot frame (along-track / cross-track) was 1–2 cm, i.e. **no measurable bias**.

Observations:

1. The EKF error is about **3× lower than the absolute sensor** alone. The sensor's 2-D RMS is $\sqrt2\,\sigma_p \approx 0.21$, the EKF's matches the steady state of Section 9.3.
2. It is about **7× lower than odometry** at the end of the test, and the gap keeps widening: the corrections remove the drift.
3. The odometry covariance reported by the node grows as predicted. Its position standard deviation went from 0.19 to 0.62 in 45 s in a circular-motion test.

---

## 12. Limitations and exercises

1. **Noise at standstill.** Encoder noise is added even when the robot is stopped, so odometry drifts while the robot stands still. Make the noise proportional to the wheel speed, $\sigma \propto |\dot\varphi|$, and compare.
2. **Rate-independent noise.** Following Section 9.1, specify the encoder noise as a density $S_c$ and draw $\sigma = \sqrt{S_c/\Delta t}$. Check that the drift no longer depends on $\Delta t$.
3. **Systematic errors.** Add a 2 % error on the wheel radius used by the odometry. How does the drift change ($\sqrt t$ vs $t$)? Can the EKF still compensate it?
4. **Filter tuning.** Change $q$ (EKF) and $\sigma_a$ (KF) by a factor of 10 in both directions. Describe the trade-off between smoothness and responsiveness.
5. **Nonlinear measurement.** Replace the absolute pose sensor with a range measurement to a fixed anchor at known position $\mathbf a$:
   $z = \|\mathbf p - \mathbf a\| + w$. Derive the Jacobian
   $H = \big[\tfrac{(\mathbf p - \mathbf a)^\top}{\|\mathbf p - \mathbf a\|}\ \ 0\big]$
   and implement the update. Which components of the state become unobservable with a single anchor?
6. **Consistency.** Compute the *normalised estimation error squared*
   $\varepsilon_k = (\mathbf x_k - \hat{\mathbf x}_k)^\top P_k^{-1} (\mathbf x_k - \hat{\mathbf x}_k)$.
   For a consistent filter its average should be close to the state dimension (3). Is our EKF consistent?
7. **Sawtooth.** Log $P_{xx}$ from `/ekf/odometry` and plot it against time. Verify the sawtooth of Section 9.3 and its steady-state values. Repeat for $f_z$ = 1, 2, 10 Hz and compare with the table of Section 9.4.
8. **Delayed measurements.** Add a 300 ms delay to `/sensors/pose` and apply the late fixes as if they were current: how large is the error at 1 m/s? Then implement the replay of Section 9.2 (a history of events with the filter state after each) and compare.

---

## 13. From simulation to the real robot: LIMO with a LiDAR

On the AgileX LIMO, [`limo_estimation`](../limo_estimation/README.md) runs the
**same `ekf` node** used with turtlesim. Only the sensors change: the node
[`limo_sensors`](../limo_estimation/limo_estimation/limo_sensors.py) turns the LIMO topics into the
`/sensors/*` topics of this lab.

- `/sensors/velocity`: $(v, \omega)$ from the wheel odometry twist (`/odom`), the prediction input.
- `/sensors/pose`: a line fitted to the LiDAR points of a side wall gives the
  distance from the wall and its angle, i.e. the lateral position $y$ and the
  heading $\theta$ in a frame aligned with the wall. $x$ is sent with variance
  $10^6$ (ROS for "unknown"), so the update with $H = I$ corrects in practice only $y$ and $\theta$.
- `/sensors/odometry`: the raw wheel odometry in the same frame; its first message is the start pose.

The robot drives open loop back and forth along the wall. $y$ and $\theta$ are
observable and their uncertainty stays bounded. Motion along the wall ($x$) is
**not observable** from a single wall: $\sigma_x$ grows like in dead reckoning.
The plot on Ctrl+C compares odometry and EKF with the LiDAR on $y$ and $\theta$. See the [package README](../limo_estimation/README.md)
for the launch commands.

## Appendix: notation and parameters

| Symbol | Meaning | Parameter ([`params.yaml`](config/params.yaml)) | Default |
|---|---|---|---|
| $r$ | wheel radius | `sensors.wheel_radius` | 0.1 |
| $b$ | wheel base | `sensors.wheel_base` | 0.5 |
| $\sigma_\varphi$ | wheel speed noise std (per sample) | `sensors.wheel_speed_std` | 1.0 rad/s |
| $f_z$ | pose sensor rate | `sensors.pose_rate` | 5 Hz |
| $\sigma_p$ | position noise std | `sensors.position_std` | 0.15 |
| $\sigma_\theta$ | heading noise std | `sensors.heading_std` | 0.08 rad |
| $\sigma_a$ | KF acceleration noise std (per step) | `kf.process_std` | 2.0 |
| $q$ | EKF process noise density (std per $\sqrt{\text s}$) | `ekf.process_std` | 0.02 |
| $v,\ \omega_0$ | figure eight speeds | `figure_eight.linear_speed`, `angular_speed` | 1.0, 0.6 |
| $\Delta t$ | prediction period (turtlesim step) | `sensors.sim_dt` (must match turtlesim) | 16 ms |
| $T$ | correction period | $1/f_z$ | 200 ms |

Units: turtlesim units (the window is about 11 × 11), radians, seconds.
