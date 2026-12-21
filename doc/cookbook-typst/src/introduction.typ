#import "/book.typ": *
#show: book-page.with(title: "Introduction")

= Introduction

This book is the mathematical reference for the sensor models shipped in the `apex-sensor-models` crate. The crate source code stays focused on the implementation; the equations, derivations, and references live here.

The crate has three modules, and the book follows them:

#table(
  columns: (auto, auto, auto),
  table.header([Module], [What it holds], [Where]),
  [`camera`], [12 camera projection models with analytic point, pose and intrinsic Jacobians, plus conversion between models], [#cross-link("/src/pinhole.typ")[Camera Models], #cross-link("/src/conversion.typ")[Conversion]],
  [`imu`], [IMU parameters, midpoint preintegration with covariance and first-order bias and calibration Jacobians, factory-calibration rectification], [#cross-link("/src/imu.typ")[IMU]],
  [`lidar`], [per-point noise, point moments, plane fitting with uncertainty, edge features, voxel maps, closed-form registration], [#cross-link("/src/lidar.typ")[LiDAR]],
)

The crate has no dependency on an optimizer: it carries sensor parameters, measurement types and sensor-side math. The factors that turn these into residuals live in #link("https://github.com/amin-abouee/apex-solver")[apex-solver].

The sections up to #link(<introduction--pose-jacobians-se3>)[Pose Jacobians] describe the camera models; the IMU and LiDAR chapters state their own frames and notation.

== Coordinate Frame

All models in this book use the #strong[RDF] computer-vision convention unless a model states otherwise:

- $X$ axis: points to the right of the image.
- $Y$ axis: points down the image.
- $Z$ axis: points forward, into the scene. The camera looks down the #strong[+Z] axis.

#strong[Exception — BAL Pinhole.] The BAL family follows the Bundler convention: the camera looks down the #strong[-Z] axis. See the #cross-link("/src/bal-pinhole.typ")[BAL Pinhole chapter].

A 3D point $p_(upright("cam")) = (x, y, z)$ is in the camera frame, with the origin at the optical centre and $z > 0$ in front of the camera.

A 2D point $p_("uv") = (u, v)$ is in pixel coordinates, with the origin at the top-left of the image. The principal point $c = (c_x , c_y )$ and the focal lengths $f_x , f_y$ are in pixels.

== Notation

#table(
  columns: (auto, auto),
  table.header([Symbol], [Meaning]),
  [$p_(upright("cam")) = (x, y, z)$], [3D point in the camera frame],
  [$p_("uv") = (u, v)$], [2D point in pixel coordinates],
  [$K = (f_x , f_y , c_x , c_y )$], [Linear intrinsics (focal lengths + principal point)],
  [$d$], [Distortion parameter vector, model-specific],
  [$theta$], [Incidence angle between a ray and the optical axis, $theta = arctan (r / z)$ with $r = sqrt(x^2 + y^2)$],
  [$phi$], [Azimuth in the image plane, $phi = arctan (y / x)$],
  [$r$], [Lateral distance in the normalised image plane, $r = sqrt(x^2 + y^2)$],
  [$r_d$], [Distorted radius, mapped to pixels by $f(r_d )$],
  [$pi$], [The projection function $p_(upright("cam")) arrow.r.bar p_("uv")$],
  [$m_x , m_y$], [Normalised image coordinates, $m_x = (u - c_x )/f_x$, $m_y = (v - c_y )/f_y$],
  [$partial _a b$], [Partial derivative of $b$ with respect to $a$],
  [$epsilon _g$], [Geometric-precision threshold, $epsilon _g = 10^(-6)$ (crate constant `GEOMETRIC_PRECISION`)],
)

== Pose Jacobians (SE(3)) <introduction--pose-jacobians-se3>

The crate exposes a pose Jacobian through #link("https://docs.rs/apex-sensor-models")[`CameraModel::jacobian_pose`]. The pose is treated as a #strong[world-to-camera] transform $T_("wc")$ so that $p_(upright("cam")) = R dot p_(upright("world")) + t$, with $R in SO (3)$ and $t in RR ^3$.

The pose perturbation is a right perturbation in the Lie algebra $frak("se") (3)$:

$ T'( delta xi ) = T dot Exp ( delta xi ), quad delta xi = ( delta rho , delta theta ) in RR ^6 $

The first three components $delta rho$ are a translation, the last three $delta theta$ are a rotation in the tangent space at the identity. The perturbed camera-frame point is

$ p_(upright("cam")) ' = R dot (I + [ delta theta ]_ times ) dot p_(upright("world")) + (t + R dot delta rho ) $

To first order, the partials of $p_(upright("cam"))$ with respect to $delta xi$ are

$ frac(partial p_(upright("cam")), partial delta rho) = R, wide frac(partial p_(upright("cam")), partial delta theta) = -R dot [p_(upright("world")) ]_ times $

The 2×6 pixel-vs-pose Jacobian is obtained by the chain rule

$ frac(partial p_("uv"), partial delta xi) = frac(partial p_("uv"), partial p_(upright("cam"))) dot frac(partial p_(upright("cam")), partial delta xi) $

with $partial p_("uv") / partial p_(upright("cam"))$ given by the point Jacobian of the chosen model and the cross-product matrix

$ [v]_ times = mat(delim: "[", 0, -v_z , v_y ; v_z , 0, -v_x ; -v_y , v_x , 0) $

== A Unified Chapter Layout

Every camera-model chapter follows the #strong[same eight-section structure] so the models can be read and compared side by side:

+ #strong[Parameters] — the intrinsic vector, its units and admissible ranges.
+ #strong[Projection] — the forward map $p_(upright("cam")) arrow.r.bar p_("uv")$, with the #strong[validity conditions of the forward map merged in] (depth, denominator, and the error each violation raises).
+ #strong[Inverse Projection] — the map $p_("uv") arrow.r.bar bold(r)$ (a unit ray), with the #strong[validity conditions of the inverse map merged in] (the domain on which a real solution exists).
+ #strong[Point Jacobian] — $partial p_("uv") / partial p_(upright("cam"))$ (2×3).
+ #strong[Intrinsic Jacobian] — $partial p_("uv") / partial ( "parameters" )$.
+ #strong[Linear Estimation] — the closed-form / least-squares initialiser, if any.
+ #strong[Example] — a minimal constructor snippet.
+ #strong[References].

Validity is therefore #strong[not] a separate section: a condition that guards the forward map lives inside #emph[Projection], and a condition that guards the inverse map lives inside #emph[Inverse Projection].

== Validity Conventions

For every model a 3D point must be in front of the camera. The depth test uses the geometric-precision threshold $epsilon _g = 10^(-6)$: a point is rejected when $z < epsilon _g$ (or $z > - epsilon _g$ for the BAL $-Z$ convention). Models built on a virtual sphere (UCM, EUCM, Double Sphere) add a geometric inequality that excludes points inside that sphere, and the algebraic inverses of those models are only real on a bounded disc $r <= r_(max) ( "parameters" )$. Each chapter states the exact inequality and the error it raises:

#table(
  columns: (auto, auto),
  table.header([Error variant], [Raised when]),
  [`ProjectionError::PointBehindCamera { z, min_z }`], [depth test $z < epsilon _g$ fails],
  [`ProjectionError::OutOfDomain { model, z }`], [the sphere/FOV/BAL geometric condition fails],
  [`ProjectionError::DenominatorTooSmall { denom, threshold }`], [the projection denominator $< epsilon _g$],
  [`UnprojectionError::PointOutsideImage { x, y }`], [the inverse map leaves the real domain],
  [`UnprojectionError::RadiusOutOfDomain { radius, max }`], [the pixel lies beyond the fisheye's field of view],
  [`UnprojectionError::NotConverged { .. }` / `Diverged { .. }`], [an iterative inverse fails to converge],
)

== The Error Hierarchy

`CameraModelError` is the crate's root error. Each variant transparently wraps one per-concern enum, so `?` lifts a leaf error to the root with no wrapper text and `source()` walks down to the leaf; every enum is `#[non_exhaustive]` with typed fields.

#table(
  columns: (auto, auto, auto),
  table.header([Enum], [Returned by], [Examples]),
  [`ParamError`], [constructors, `validate_params`, `TryFrom<&[f64]>`], [`FocalLengthNotPositive`, `PrincipalPointNotFinite`, `ParameterOutOfRange { param, min, max, value }`, `ParamCount { model, expected, actual }`, `DistortionVariant`, `ThinPrismNotZero`],
  [`ProjectionError`], [`project`], [the variants in the table above],
  [`UnprojectionError`], [`unproject`], [the variants in the table above],
  [`EstimationError`], [`linear_estimation`], [`PointCountMismatch`, `TooFewPoints`, `DegenerateFocalLength`, `SvdSolve`, `InvalidEstimate`],
  [`ConversionError`], [`convert_camera`], [`TooFewRays`, `InvalidInitial`, `InitialCannotProject`],
)

The sibling `imu` and `lidar` modules follow the same typed-error pattern:

- #strong[`ImuError` / `ImuResult`] (`imu` module): wraps #link("https://docs.rs/apex-sensor-models")[`PreintegrationError`] (`NonPositiveInterval`, `EmptyIntegration`), `InvalidParameter`, and `FactoryCalibration` (used by `ImuRectification::parse`).
- #strong[`LidarError` / `LidarResult`] and #strong[`PlaneError` / `PlaneResult`] (`lidar` module): `LidarError` covers voxel-map and registration failures (`InvalidVoxelSize`, `TooFewPoints`, `SizeMismatch`, `Degenerate`, `SvdFailed`, `NonFinite`); `PlaneError` covers per-voxel plane fits (`TooFewPoints`, `CovarianceCountMismatch`, `NonFinite`, `Degenerate`) and is returned unlogged so callers can skip degenerate voxels.

Each has a result alias (`ParamResult`, `ProjectionResult`, …). Constructors, `linear_estimation` and `convert_camera` log their error once, where it is found; `project` and `unproject` do #strong[not] log, because the solver calls them per observation and a failure there is data, not an event. `TryFrom<&[f64]>` checks the exact length and validates the values, and does not log for the same reason. `project_batch` returns one `ProjectionResult` per point; it no longer encodes a failed point as a `(1e6, 1e6)` sentinel.

== The Projection Deficit

`CameraModel::projection_deficit(&p_cam)` returns `(deficit, ∂deficit/∂p_cam)`: the signed depth by which a camera-frame point lies outside the model's projection domain, and its gradient. A point two metres behind a pinhole camera has a deficit of `2` and a gradient of `(0, 0, −1)`, pointing toward validity; inside the domain the deficit is non-positive. Each model states its own domain geometry: the default z-forward test, the BAL `-Z` convention, and the double sphere's cone `z > −w₂·‖p‖`.

The deficit is #emph[defined and tested] but deliberately #strong[not charged] by the solver's `ProjectionFactor`: an experiment that added it as a barrier made the benchmarks worse and was reverted (at BAL t257 it charged 3.29e12 against a 6.86e4 golden cost at the initial guess, and the solve stopped making progress). It is there for a barrier formulation that survives the bundle-adjustment benchmarks.

== Number of Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Model], [Linear $K$], [Distortion], [Total]),
  [Pinhole], [4], [0], [4],
  [RadTan], [4], [5], [9],
  [Kannala-Brandt], [4], [4], [8],
  [Fisheye62 (Project Aria)], [4], [8], [12],
  [Fisheye624 (Project Aria)], [4], [12], [16],
  [FOV], [4], [1], [5],
  [UCM], [4], [1], [5],
  [EUCM], [4], [2], [6],
  [Double Sphere], [4], [2], [6],
  [F-Theta], [2 (only $c_x , c_y$)], [4], [6],
  [BAL Pinhole (`BALPinholeCamera`)], [1 ($f$ only)], [2], [3],
)

== Build the Book

```bash
# install once
cargo install mdbook --locked
cargo install mdbook-katex --locked

# from the cookbook directory
mdbook serve doc/cookbook --open
mdbook build doc/cookbook
```
