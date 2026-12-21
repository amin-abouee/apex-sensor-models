#import "/book.typ": *
#show: book-page.with(title: "IMU: Preintegration and Rectification")

= IMU: Preintegration and Rectification

Sensor-side IMU math: the preintegrated relative-motion increments between two keyframes, their covariance, and the first-order Jacobians with respect to the IMU biases and calibration. The factors that turn a preintegration into residuals live in the solver; this crate stops at the increments.

== Notation

#table(
  columns: (auto, auto),
  table.header([Symbol], [Meaning]),
  [$omega _m , a_m$], [raw gyroscope reading $[ upright("rad/s") ]$ and accelerometer reading (specific force) $[ upright("m/s^2") ]$],
  [$b_g , b_a$], [gyroscope and accelerometer bias],
  [$t_0 , t_1$], [keyframe times; the integration interval is $Delta t = t_1 - t_0$],
  [$Delta R, Delta v, Delta p$], [rotation, velocity and position increments, in the #strong[body frame at $t_0$]],
  [$sigma _g , sigma _a$], [gyroscope and accelerometer noise spectral densities],
  [$sigma _("gw") , sigma _("aw")$], [gyroscope and accelerometer bias random walks],
)

The state vector `SpeedAndBias` is 9-dimensional: world-frame velocity $v$ (indices 0-2), gyroscope bias $b_g$ (3-5) and accelerometer bias $b_a$ (6-8).

== Parameters and measurements

`ImuParameters` holds the sensor model: the extrinsics `t_bs` (note: #strong[body-from-sensor], the opposite of what the name suggests to most readers; `rotation_body_from_sensor()` states it once), the saturation thresholds `a_max` and `g_max`, the four noise densities, the initial bias uncertainties and estimates, gravity magnitude and the accelerometer scale factors. `ImuMeasurement` is a timestamped `ImuSensorReadings` pair (gyroscope, accelerometer).

== Midpoint preintegration

`ImuPreintegration` accumulates the measurements between $t_0$ and $t_1$ with midpoint integration, following the OKVIS2-X formulation. Every accumulated quantity is expressed in the #strong[body frame at $t_0$], so the result does not depend on the global pose of the first keyframe.

Given ordered samples `[t_0_meas, t_1_meas]` overlapping `[t_0, t_1]`, each step executes:

+ #strong[Boundary interpolation and saturation check.] At the start ($t_0$) and end ($t_1$) of the interval, raw gyroscope, accelerometer, and temperature readings are linearly interpolated onto the boundary. If any axis of the interval endpoints exceeds `g_max` or `a_max`, the corresponding noise variance multiplier is scaled by $100 times$.
+ #strong[Calibrated sensor evaluation.] Using the midpoint raw readings $( omega _m , a_m )$ and relative temperature $T_("rel") = T(t) - T(t_0 )$ around the 26-DoF calibration reference, true body-frame rates and specific forces are
$ omega _("true") & = R_("bs") ((I + G) thin omega _m + T_("rel") thin (g_t ⊙ omega _m ) - b_g ), \ a_("true") & = R_("bs") ((a_m + s_(a, "cal") ⊙ a_m + upright("sym") (c) thin a_m + a_r times a_m - b_a ) ⊘ s_a ). $
(For uncalibrated integration, $G = 0$, $s_(a, "cal") = c = a_r = g_t = 0$, leaving $omega _("true") = R_("bs") ( omega _m - b_g )$ and $a_("true") = R_("bs") ((a_m - b_a ) ⊘ s_a )$.)
+ #strong[Quaternion and midpoint rotation update.] With $phi = frac(1, 2) ‖ omega _("true") ‖ Delta t$,
$ delta q = mat(delim: "[", cos phi; upright("sinc") ( phi ) thin frac(1, 2) omega _("true") Delta t) , wide Delta q_(k+1) = Delta q_k dot delta q, wide C_("mid") = frac(1, 2) (C_k + C_(k+1) ). $
+ #strong[Velocity and position integration.]
$ C_("int") & + = C_("mid") thin Delta t, & C_("dint") & + = C_("int,old") thin Delta t + frac(1, 2) C_("mid") thin Delta t^2 , \ Delta v & + = C_("mid") thin a_("true") thin Delta t, & Delta p & + = Delta v_("old") thin Delta t + frac(1, 2) C_("mid") thin a_("true") thin Delta t^2 . $
The quadratic position coefficient is $frac(1, 2)$ (not OKVIS's $frac(1, 4)$) because $C_("mid")$ is already the average $frac(1, 2) (C_k + C_(k+1) )$ rather than a sum.
+ #strong[Sub-Jacobian propagation.] With $bold(J) _r = bold(J) _r ( omega _("true") Delta t)$ in $SO (3)$, the $t_1$-frame (`cross`) and $t_0$-frame (`dalpha_db_g`) rotation-bias Jacobians advance via $"cross" _(k+1) = delta R^ top "cross" _k + bold(J) _r R_("bs") Delta t$ and `dalpha_db_g` $+ = C_(k+1) bold(J) _r R_("bs") Delta t$, feeding midpoint updates for `dv_db_g`, `dp_db_g`, and the 26-DoF calibration sub-Jacobians.

The increment is exposed as an $SE _2 (3)$ element through `delta_se23()` (and as $SGal (3)$ through `delta_sgal3()`), which the solver's IMU factors consume. `ImuPreintegration::propagation` provides the matching dead-reckoning helper for propagating an `SE3` pose and `SpeedAndBias` forward in world frame with gravity $[0, 0, g]^ top$.

The constructors validate the interval: `try_new*` return `PreintegrationError::NonPositiveInterval` for a non-finite or non-forward interval and `PreintegrationError::EmptyIntegration` when measurements do not overlap `[t_0, t_1]` (wrapping into `ImuError::Preintegration`). Use `try_new*` on external data; `new*` are conveniences for validated inputs.

== Covariance

The covariance is propagated in the four-component form

$ P = sigma _g ^2 P_0 + sigma _a ^2 P_1 + sigma _("gw") ^2 P_2 + sigma _("aw") ^2 P_3 $

matching the `dPdsigma_` decomposition of OKVIS2-X exactly. Keeping the four terms separate means the noise densities can be changed without re-integrating. `p_delta()` returns the combined covariance, `square_root_information()` and `kinematic_square_root_information()` the whitening factors, and `add_covariance_floor` adds a small diagonal so a short interval stays invertible.

== Bias and calibration Jacobians

When the bias estimate changes by a small amount, the increments are corrected to first order instead of re-integrating. The accessors carry the Jacobians of the increments with respect to each bias:

#table(
  columns: (auto, auto, auto),
  table.header([Accessors], [Increment], [With respect to]),
  [`dalpha_db_g` ($t_0$ left-tangent), `dtheta_db_g` ($= - Delta R^ top "dalpha_db_g"$, right-tangent)], [rotation], [gyroscope bias],
  [`dv_db_g`, `dp_db_g`], [velocity, position], [gyroscope bias],
  [`dv_db_a` ($= C_("int") R_("bs") diag (1/s_a )$), `dp_db_a` ($= C_("dint") R_("bs") diag (1/s_a )$)], [velocity, position], [accelerometer bias (magnitude; sign applied at call site)],
)

`redo_preintegration` re-integrates the stored measurements around a new bias linearization point, and `append` extends an interval with later samples.

The calibrated constructors (`try_new_calibrated`, `try_new_full_calibrated`) additionally track the Jacobians with respect to the 26-DoF hardware calibration `ImuCalibrationRef` (`IMU_CALIBRATION_DIM = 26`), the linearization point of the integration:

#table(
  columns: (auto, auto, auto, auto),
  table.header([Block], [DoF], [Meaning], [Jacobian accessors]),
  [`gyro_matrix`], [9], [gyroscope scale and misalignment $G$, $omega _(cal) + = G thin omega _("raw")$], [`dtheta_dgm`, `dv_dgm`, `dp_dgm`],
  [`accel_scale`], [3], [diagonal accelerometer scale $s_a$], [`dv_dsa`, `dp_dsa`],
  [`accel_cross`], [3], [symmetric off-diagonal shear $[c_("xy") , c_("xz") , c_("yz") ]$], [`dv_dacc_cross`, `dp_dacc_cross`],
  [`accel_align`], [3], [skew-symmetric misalignment $a_r$, $a_(cal) + = a_r times a_("raw")$], [`dv_dacc_align`, `dp_dacc_align`],
  [`gyro_temp`], [3], [thermal gyroscope scale slope $g_t$], [`dtheta_dgt`, `dv_dgt`, `dp_dgt`],
  [`bias_temp`], [3], [thermal gyroscope bias slope $b_t$], [(enters the bias random-walk residual)],
  [`time_offset`], [2], [clock offsets `[dt_cam_imu, dt_acc_gyro]`], [`dtheta_dtm`, `dv_dtm`, `dp_dtm`],
)

== Rectification of factory calibration

Meta's Aria calibration models each sensor as

$ "raw" = M dot "true" + b $

so the rectified (true) value is

$ "true" = M^(-1) ( "raw" - b) $

the same as the Project Aria tools' `raw_to_rectified`. $M$ is a nearly-identity scale and misalignment matrix (factory values are up to 1.5 % off the identity on the gyroscope) and the biases are a few hundredths of $upright("m/s^2")$ and a few thousandths of $upright("rad/s")$.

- `ImuChannelRectifier` precomputes $M^(-1)$ and $b$ so many samples are rectified without inverting $M$ on every reading; `try_rectifier` returns `None` when $M$ is singular.
- `ImuRectification` holds the `accelerometer` and `gyroscope` channels plus `device_from_imu: Option<Isometry3<f64>>` ($T_("Device,Imu")$); `ImuRectification::parse` reads the factory `calib_json` text (needs the `json` feature) and returns `ImuError::FactoryCalibration` when a required entry is missing or singular.
- The calibration also gives each sensor's `time_offset_s` to the device clock. It is #strong[reported but not applied] here.

Extracting `calib_json` from a VRS recording is the job of #link("https://github.com/amin-abouee/apex-io")[apex-io].

== References

- The OKVIS2-X preintegration and covariance formulation that this module follows.
- C. Forster et al., "On-Manifold Preintegration for Real-Time Visual-Inertial Odometry", T-RO 2017.
