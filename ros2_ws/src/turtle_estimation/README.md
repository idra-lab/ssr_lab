# Kalman Filter for Robot Localization Using Wheel Encoders and GPS

## 1. System Definition

Consider a mobile robot moving on a 2D plane under the following assumptions:

- The robot moves on a planar surface.
- Its orientation $\theta$ is constant and known.
- Wheel encoders measure the robot's linear velocity.
- GPS provides measurements of the robot's position $(x,y)$.

We define the state vector as:

$$
\mathbf{x}_k =
\begin{bmatrix}
x_k\\
y_k
\end{bmatrix}
$$

The wheel encoders provide the linear velocity $v_k$.

Since the orientation $\theta$ is constant, the robot's kinematic model is:

$$
\begin{cases}
\dot{x}=v\cos\theta\\
\dot{y}=v\sin\theta
\end{cases}
$$

## 2. Discrete-Time Dynamic Model

Using a sampling time $T_s$, we discretize the continuous-time equations:

$$
x_{k+1}=x_k+v_kT_s\cos\theta
$$

$$
y_{k+1}=y_k+v_kT_s\sin\theta
$$

The system can be expressed in state-space form:

$$
\mathbf{x}_{k+1}=A\mathbf{x}_k+Bu_k+w_k
$$

where:

$$
A=
\begin{bmatrix}
1&0\\
0&1
\end{bmatrix}
$$

$$
B=
\begin{bmatrix}
T_s\cos\theta\\
T_s\sin\theta
\end{bmatrix}
$$

$$
u_k=v_k
$$

Here, $w_k$ represents the process noise, accounting for uncertainties in the motion model and encoder measurements.

Therefore:

$$
\boxed{
\mathbf{x}_{k+1}
=
\mathbf{x}_k+
\begin{bmatrix}
T_s\cos\theta\\
T_s\sin\theta
\end{bmatrix}v_k+w_k
}
$$

This is a linear discrete-time system because the orientation is constant and known.

## 3. GPS Measurement Model

The GPS provides direct measurements of the robot's position:

$$
z_k=
\begin{bmatrix}
x_{GPS}\\
y_{GPS}
\end{bmatrix}
$$

The measurement equation is:

$$
z_k=H\mathbf{x}_k+\nu_k
$$

where $\nu_k$ represents GPS measurement noise.

The measurement matrix is:

$$
H=
\begin{bmatrix}
1&0\\
0&1
\end{bmatrix}
$$

Since the GPS directly measures both position coordinates, both state variables are observable from a single GPS measurement.

## 4. Kalman Filter Algorithm

The Kalman Filter alternates between two main steps: prediction and correction.

### 4.1 Prediction Step

The prediction step uses the wheel encoder measurements and the robot's motion model to estimate its next position.

**State prediction:**

$$
\hat{\mathbf{x}}_k^-
=
A\hat{\mathbf{x}}_{k-1}+Bu_k
$$

**Covariance prediction:**

$$
P_k^-=AP_{k-1}A^T+Q
$$

where:

- $P_k^-$ is the predicted state covariance.
- $Q$ is the process noise covariance matrix.
- $u_k$ is the velocity measured by the encoders.

The prediction uncertainty generally increases over time because of encoder noise and model inaccuracies.

### 4.2 Correction Step

When a new GPS measurement becomes available, the filter compares it with the predicted position.

**Kalman Gain calculation:**

$$
K_k=P_k^-H^T(HP_k^-H^T+R)^{-1}
$$

where $R$ is the GPS measurement noise covariance matrix.

**State correction:**

$$
\hat{\mathbf{x}}_k=
\hat{\mathbf{x}}_k^-+
K_k(z_k-H\hat{\mathbf{x}}_k^-)
$$

**Covariance update:**

$$
P_k=(I-K_kH)P_k^-
$$

The Kalman Gain determines how much the filter trusts the predicted position compared with the GPS measurement.

- If GPS measurements are very noisy (large $R$), the filter relies more on the prediction.
- If encoder measurements are very noisy (large $Q$), the filter relies more on GPS corrections.

The result is a position estimate that combines information from both sensors.

---

## 5. What Happens If Only GPS Is Used?

If wheel encoders are not available, the prediction model cannot rely on measured velocity.

There are two possible approaches.

### 5.1 Assuming Constant and Known Velocity

The simplest approach is to assume that the robot moves with a known constant velocity $v$.

The motion model becomes:

$$
\mathbf{x}_{k+1}
=
\mathbf{x}_k+
\begin{bmatrix}
T_s v\cos\theta\\
T_s v\sin\theta
\end{bmatrix}
+w_k
$$

In this case, the filter predicts the robot's position assuming that its velocity remains constant.

However, if the actual velocity changes, the prediction becomes inaccurate.

GPS measurements can correct the position estimate whenever new measurements arrive.

### 5.2 Estimating Velocity as an Additional State

A more flexible approach is to include velocity in the state vector:

$$
\mathbf{x}_k=
\begin{bmatrix}
x_k\\
y_k\\
v_k
\end{bmatrix}
$$

We assume that velocity is approximately constant between consecutive time steps:

$$
v_{k+1}=v_k+w_v
$$

The resulting dynamic model is:

$$
\begin{cases}
x_{k+1}=x_k+T_sv_k\cos\theta\\
y_{k+1}=y_k+T_sv_k\sin\theta\\
v_{k+1}=v_k
\end{cases}
$$

In matrix form:

$$
\mathbf{x}_{k+1}=A\mathbf{x}_k+w_k
$$

with:

$$
A=
\begin{bmatrix}
1&0&T_s\cos\theta\\
0&1&T_s\sin\theta\\
0&0&1
\end{bmatrix}
$$

The GPS measurement model becomes:

$$
z_k=H\mathbf{x}_k+\nu_k
$$

where:

$$
H=
\begin{bmatrix}
1&0&0\\
0&1&0
\end{bmatrix}
$$

Although GPS does not directly measure velocity, the filter can estimate it by observing consecutive position measurements.

For this model, the system is observable provided that $T_s\neq0$.

This approach allows the Kalman Filter to estimate both position and velocity without using wheel encoders.

---

## 6. What Happens If Only Wheel Encoders Are Used?

If GPS measurements are not available, the filter relies entirely on the motion model and encoder measurements.

The position is obtained by integrating the measured velocity:

$$
x_{k+1}=x_k+v_kT_s\cos\theta
$$

$$
y_{k+1}=y_k+v_kT_s\sin\theta
$$

This process is known as **Dead Reckoning**.

The main disadvantage is that encoder errors accumulate over time.

For example:

- Encoder noise introduces errors in the estimated velocity.
- Wheel slippage causes discrepancies between measured and actual motion.
- Small velocity errors accumulate when integrated over time.

Without an external reference such as GPS, these accumulated errors cannot be corrected.

Consequently, the estimated trajectory gradually drifts away from the actual trajectory.

In this configuration, a Kalman Filter can propagate uncertainty, but it cannot correct the position using independent measurements.

---

## 7. Comparison Between the Three Configurations

| Configuration  | Prediction                                      | Correction             | Main limitation                                          |
| -------------- | ----------------------------------------------- | ---------------------- | -------------------------------------------------------- |
| Encoders + GPS | Encoder measurements                            | GPS measurements       | Requires both sensors                                    |
| GPS only       | Motion model with assumed or estimated velocity | GPS measurements       | Velocity estimation depends on GPS quality and frequency |
| Encoders only  | Encoder measurements                            | No external correction | Accumulation of drift over time                          |

### Summary

**Encoders + GPS:**

This is sensor fusion. Encoders provide frequent motion information, while GPS periodically corrects the estimated position. This is generally the most robust configuration of the three.

**GPS only:**

The robot's velocity can be assumed constant or estimated as part of the state vector. GPS measurements correct the predicted position, but the quality of the estimate depends on GPS accuracy and sampling frequency.

**Encoders only:**

The robot uses Dead Reckoning to estimate its position. Since there are no external measurements, errors accumulate over time and the position estimate progressively drifts.

## 8. Final Considerations

The main purpose of the Kalman Filter is to combine a mathematical model of the system with noisy sensor measurements.

The prediction step propagates the state using the motion model, while the correction step incorporates new sensor information.

The quality of the final estimate depends on the accuracy of the dynamic model and the correct selection of the process and measurement noise covariance matrices, $Q$ and $R$.

For a robot with known constant orientation, all the models presented above are linear, so a standard Kalman Filter is sufficient; an Extended Kalman Filter is not required.