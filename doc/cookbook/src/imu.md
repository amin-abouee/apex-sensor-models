# IMU: Preintegration and Rectification

Sensor-side IMU math: the preintegrated relative-motion increments between two keyframes, their
covariance, and the first-order Jacobians with respect to the IMU biases and calibration. The factors
that turn a preintegration into residuals live in the solver; this crate stops at the increments.

## Notation

| Symbol | Meaning |
|---|---|
| $\omega_m, a_m$ | raw gyroscope reading $[\mathrm{rad/s}]$ and accelerometer reading (specific force) $[\mathrm{m/s^2}]$ |
| $b_g, b_a$ | gyroscope and accelerometer bias |
| $t_0, t_1$ | keyframe times; the integration interval is $\Delta t = t_1 - t_0$ |
| $\Delta R, \Delta v, \Delta p$ | rotation, velocity and position increments, in the **body frame at $t_0$** |
| $\sigma_g, \sigma_a$ | gyroscope and accelerometer noise spectral densities |
| $\sigma_{gw}, \sigma_{aw}$ | gyroscope and accelerometer bias random walks |

The state vector `SpeedAndBias` is 9-dimensional: world-frame velocity $v$ (indices 0-2), gyroscope bias
$b_g$ (3-5) and accelerometer bias $b_a$ (6-8).

## Parameters and measurements

`ImuParameters` holds the sensor model: the extrinsics `t_bs` (note: **body-from-sensor**, the opposite of
what the name suggests to most readers; `rotation_body_from_sensor()` states it once), the saturation
thresholds `a_max` and `g_max`, the four noise densities, the initial bias uncertainties and estimates,
gravity magnitude and the accelerometer scale factors. `ImuMeasurement` is a timestamped
`ImuSensorReadings` pair (gyroscope, accelerometer).

## Midpoint preintegration

`ImuPreintegration` accumulates the measurements between $t_0$ and $t_1$ with midpoint integration,
following the OKVIS2-X formulation. Every accumulated quantity is expressed in the body frame at $t_0$, so
the result does not depend on the global pose of the first keyframe. Bias-corrected readings are

$$
\hat\omega = \omega_m - b_g, \qquad \hat a = a_m - b_a
$$

and the increments $\Delta R$, $\Delta v$, $\Delta p$ are integrated across each sample interval. The
increment is exposed as an $\mathrm{SE}_2(3)$ element through `delta_se23()` (and as $\mathrm{SGal}(3)$
through `delta_sgal3()`), which is what the solver's IMU factors consume.

The constructors validate the interval: `try_new*` return an error for a non-finite or non-forward
interval (`NonPositiveInterval`) and for measurements that do not overlap it (`EmptyIntegration`). Use the
`try_new*` forms on external data; `new*` are the infallible-looking conveniences for inputs you control.

## Covariance

The covariance is propagated in the four-component form

$$
P = \sigma_g^2 P_0 + \sigma_a^2 P_1 + \sigma_{gw}^2 P_2 + \sigma_{aw}^2 P_3
$$

matching the `dPdsigma_` decomposition of OKVIS2-X exactly. Keeping the four terms separate means the
noise densities can be changed without re-integrating. `p_delta()` returns the combined covariance,
`square_root_information()` and `kinematic_square_root_information()` the whitening factors, and
`add_covariance_floor` adds a small diagonal so a short interval stays invertible.

## Bias and calibration Jacobians

When the bias estimate changes by a small amount, the increments are corrected to first order instead of
re-integrating. The accessors carry the Jacobians of the increments with respect to each bias:

| Accessors | Increment | With respect to |
|---|---|---|
| `dalpha_db_g`, `dtheta_db_g` | rotation | gyroscope bias |
| `dv_db_g`, `dp_db_g` | velocity, position | gyroscope bias |
| `dv_db_a`, `dp_db_a` | velocity, position | accelerometer bias |

`redo_preintegration` re-integrates the stored measurements around a new bias linearization point, and
`append` extends an interval with later samples.

The calibrated constructors (`try_new_calibrated`, `try_new_full_calibrated`) additionally track the
Jacobians with respect to the 26-DoF hardware calibration `ImuCalibrationRef`
(`IMU_CALIBRATION_DIM = 26`), the linearization point of the integration:

| Block | DoF | Meaning | Jacobian accessors |
|---|:---:|---|---|
| `gyro_matrix` | 9 | gyroscope scale and misalignment $G$, $\omega_{cal} \mathrel{+}= G\,\omega_{raw}$ | `dtheta_dgm`, `dv_dgm`, `dp_dgm` |
| `accel_scale` | 3 | diagonal accelerometer scale $s_a$ | `dv_dsa`, `dp_dsa` |
| `accel_cross` | 3 | symmetric off-diagonal shear $[c_{xy}, c_{xz}, c_{yz}]$ | `dv_dacc_cross`, `dp_dacc_cross` |
| `accel_align` | 3 | skew-symmetric misalignment $a_r$, $a_{cal} \mathrel{+}= a_r \times a_{raw}$ | `dv_dacc_align`, `dp_dacc_align` |
| `gyro_temp` | 3 | thermal gyroscope scale slope $g_t$ | `dtheta_dgt`, `dv_dgt`, `dp_dgt` |
| `bias_temp` | 3 | thermal gyroscope bias slope $b_t$ | (enters the bias random-walk residual) |
| `time_offset` | 2 | clock offsets `[dt_cam_imu, dt_acc_gyro]` | `dtheta_dtm`, `dv_dtm`, `dp_dtm` |

## Rectification of factory calibration

Meta's Aria calibration models each sensor as

$$
\text{raw} = M \cdot \text{true} + b
$$

so the rectified (true) value is

$$
\text{true} = M^{-1}(\text{raw} - b)
$$

the same as the Project Aria tools' `raw_to_rectified`. $M$ is a nearly-identity scale and misalignment
matrix (factory values are up to 1.5 % off the identity on the gyroscope) and the biases are a few
hundredths of $\mathrm{m/s^2}$ and a few thousandths of $\mathrm{rad/s}$.

- `ImuChannelRectifier` precomputes $M^{-1}$ and $b$ so many samples are rectified without inverting
  $M$ on every reading; `try_rectifier` fails when $M$ is singular.
- `ImuRectification` holds the accelerometer and gyroscope channels; `ImuRectification::parse` reads the
  factory `calib_json` text and needs the `json` feature.
- The calibration also gives each sensor's time offset to the device clock. It is **reported but not
  applied** here.

Extracting `calib_json` from a VRS recording is the job of
[apex-io](https://github.com/amin-abouee/apex-io).

## References

- The OKVIS2-X preintegration and covariance formulation that this module follows.
- C. Forster et al., "On-Manifold Preintegration for Real-Time Visual-Inertial Odometry", T-RO 2017.
