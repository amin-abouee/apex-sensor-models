<table>
  <tr>
    <td align="left" width="150">
      <img src="assets/apex_sensor_models.png?raw=true" alt="apex-sensor-models logo" width="130" />
    </td>
    <td align="left" valign="middle">
      <h1>apex-sensor-models</h1>
      <b>Sensor models for robotics and SLAM: camera projection models, IMU preintegration and LiDAR point-cloud math.</b>
    </td>
  </tr>
</table>

**Cookbook:** https://amin-abouee.github.io/apex-sensor-models/ — projection equations,
Jacobian derivations and references for every model.

## Modules

| Module | What it holds |
|---|---|
| `camera` | 12 camera projection models with analytic point, pose and intrinsic Jacobians; `convert_camera` between models |
| `imu` | `ImuParameters`, midpoint `ImuPreintegration` with covariance and first-order bias and calibration Jacobians, `ImuRectification` for Aria factory calibration (needs the `json` feature) |
| `lidar` | `point_covariance`, `Moments`, plane fitting with uncertainty (`fit_plane`, `fit_plane_pca`, `fit_plane_irls`), edge features, voxel maps (`VoxelHash`, `VoxelMap`) and `align_kabsch` |

The crate has no dependency on an optimizer. The factors that turn these models into residuals live in
[apex-solver](https://github.com/amin-abouee/apex-solver). It continues the earlier `apex-camera-models`
crate (the camera models are now the `camera` module); its history is part of this repository.

## What's new in 0.7.0 — dependency alignment with apex-manifolds 0.6.0

- **Dependency & ecosystem alignment** — Bumps `apex-manifolds` from `0.5.0` to `0.6.0` for
  compatibility with `apex-solver 1.7.0` and `apex-io 0.7.0`. See the [changelog](CHANGELOG.md).

## What's new in 0.6.0 — IMU and LiDAR models, renamed from apex-camera-models

- **New crate name.** `apex-camera-models` is now `apex-sensor-models`, continuing its version line
  (0.5.0 → 0.6.0). The camera models moved into the `camera` module and are otherwise unchanged.
- **`imu` module.** Midpoint `ImuPreintegration` with the four-component OKVIS2-X covariance, `SE_2(3)` and
  `SGal(3)` increments, first-order Jacobians with respect to the biases and the 26-DoF hardware calibration,
  and Aria factory-calibration rectification (`ImuRectification`, behind the new `json` feature).
- **`lidar` module.** Per-point noise, mergeable `Moments`, plane fits with propagated uncertainty, edge
  features, voxel maps (`VoxelHash`, `VoxelMap`) and closed-form registration (`align_kabsch`).
- **Breaking:** the crate and import path changed. Migrate with `use apex_camera_models::X` →
  `use apex_sensor_models::camera::X`. See the [changelog](CHANGELOG.md).

## What's new in 0.5.0 — hierarchical errors, Aria fisheye models, conversion

*(Released as `apex-camera-models`.)*

- **`Fisheye62Camera` and `Fisheye624Camera`** — Project Aria's fisheye models (12 and 16
  parameters, the latter being LaMAria's `RAD_TAN_THIN_PRISM_FISHEYE`), with analytic
  Jacobians and Newton unprojection; Aria's single-focal-length vectors convert with
  `from_aria_params` / `to_aria_params`.
- **`convert_camera`** fits a camera of any model to another's rays and reports the residual
  in pixels; exact `From` embeddings Kannala-Brandt → Fisheye62 → Fisheye624.
- **Hierarchical errors** — `CameraModelError` wraps `ParamError`, `ProjectionError`,
  `UnprojectionError`, `EstimationError` and `ConversionError`; `project_batch` returns one
  result per point instead of `(1e6, 1e6)` sentinels.
- **Breaking:** `DistortionModel` gains the `Fisheye62` and `Fisheye624` variants (an
  exhaustive `match` needs two more arms), and the error types above replace the old ones.
  See the [changelog](CHANGELOG.md).

## What's new in 0.4.0 — validation & domain geometry

- **`KannalaBrandtCamera::unproject` rejects out-of-domain and non-converged rays**
  (an `UnprojectionError`) instead of silently clamping, matching the
  validation the f-theta model already performed.
- **`projection_deficit`** — the signed depth deficit of a camera-frame point outside a
  model's projection domain, with its gradient; per-model domain geometry (z-forward
  default, BAL z-backward, double-sphere cone) is now explicit and unit-tested. Not yet
  charged by the solver. See the [changelog](CHANGELOG.md).

## What's new in 0.3.0 — Cookbook overhaul

The [cookbook](#cookbook) was rebuilt so every model chapter follows the **same eight-section
template** (Parameters → Projection → Inverse Projection → Point Jacobian → Intrinsic Jacobian
→ Linear Estimation → Example → References), with the geometric **validity conditions merged
into** the Projection and Inverse-Projection sections. All formulas were re-derived from the
implementation — correcting several inverse-projection formulas (the UCM Mei ξ-sphere inverse,
the EUCM numerator, the Kannala-Brandt ray reconstruction, and the f-theta point Jacobian) —
and prose now uses inline `$...$` math throughout.

## Cookbook

For the full mathematical formulations, Jacobian derivations, and references, see the
[apex-sensor-models cookbook](https://amin-abouee.github.io/apex-sensor-models/). The cookbook is the
canonical source for projection equations, unprojection strategies, parameter layouts,
and validation rules. The per-model source files link back to the relevant chapter.

## Overview

The `camera` module provides a comprehensive collection of camera projection models commonly used in computer vision applications including bundle adjustment, SLAM, visual odometry, and Structure-from-Motion (SfM). Each camera model implements analytic Jacobians for efficient nonlinear optimization.

Camera models are essential for:
- **Bundle Adjustment**: Jointly optimizing camera poses, 3D structure, and camera parameters
- **Visual SLAM**: Real-time camera tracking and mapping
- **Structure-from-Motion**: 3D reconstruction from image sequences
- **Camera Calibration**: Estimating intrinsic and distortion parameters
- **Image Rectification**: Removing lens distortion

All models implement the `CameraModel` trait providing a unified interface for projection, unprojection, Jacobian computation, and parameter validation.

## Supported Camera Models

### Pinhole Models (No Distortion)

- **Pinhole**: Standard pinhole camera
  - Parameters: 4 (fx, fy, cx, cy)
  - FOV: ~60°
  - Use: Standard perspective cameras, initial estimates

- **BAL Pinhole**: Bundle Adjustment in the Large format
  - Parameters: 6 (fx, fy, cx, cy, k1, k2)
  - FOV: ~60°
  - Convention: Camera looks down **-Z axis**
  - Use: BAL dataset compatibility, with radial distortion

- **BAL Pinhole Strict**: Strict BAL format (Bundler convention)
  - Parameters: 3 (f, k1, k2)
  - FOV: ~60°
  - Constraints: fx = fy = f, cx = cy = 0
  - Use: Bundler-compatible bundle adjustment

### Distortion Models

- **RadTan (Radial-Tangential)**: OpenCV/Brown-Conrady model
  - Parameters: 9 (fx, fy, cx, cy, k1, k2, p1, p2, k3)
  - FOV: ~100°
  - Distortion: Radial (k1, k2, k3) + Tangential (p1, p2)
  - Use: Most standard cameras with lens distortion, OpenCV compatibility

- **Kannala-Brandt**: GoPro-style fisheye
  - Parameters: 8 (fx, fy, cx, cy, k1, k2, k3, k4)
  - FOV: ~180°
  - Distortion: Polynomial d(θ) = θ + k₁θ³ + k₂θ⁵ + k₃θ⁷ + k₄θ⁹
  - Use: Action cameras, GoPro, OpenCV fisheye calibration

- **Fisheye62** (Project Aria): fisheye with six radial and two tangential terms
  - Parameters: 12 (fx, fy, cx, cy, k0..k5, p0, p1)
  - FOV: ~180°
  - Distortion: R(θ) = θ + k₀θ³ + … + k₅θ¹³ in the incidence angle, then tangential
  - Use: Project Aria glasses; `Fisheye624` without thin-prism terms

- **Fisheye624** (Project Aria, `RAD_TAN_THIN_PRISM_FISHEYE` in LaMAria): fisheye with radial, tangential and thin-prism terms
  - Parameters: 16 (fx, fy, cx, cy, k0..k5, p0, p1, s0..s3); Aria's own vector has one focal length, 15 entries
  - FOV: ~180°
  - Distortion: `Fisheye62` plus thin-prism terms s₀..s₃
  - Use: Project Aria SLAM and RGB cameras, the LaMAria dataset
  - Source: Meta's [Project Aria camera intrinsic models](https://facebookresearch.github.io/projectaria_tools/docs/tech_insights/camera_intrinsic_models) and `FisheyeRadTanThinPrism.h` in [projectaria_tools](https://github.com/facebookresearch/projectaria_tools)

### Omnidirectional Models

- **FOV (Field-of-View)**: Variable FOV distortion
  - Parameters: 5 (fx, fy, cx, cy, ω)
  - FOV: Variable (controlled by ω)
  - Distortion: Atan-based
  - Use: SLAM with wide-angle cameras, fisheye

- **UCM (Unified Camera Model)**: Unified projection
  - Parameters: 5 (fx, fy, cx, cy, α)
  - FOV: >90°
  - Projection: Unified sphere model
  - Use: Catadioptric cameras, wide FOV cameras

- **EUCM (Enhanced Unified Camera Model)**: Extended UCM
  - Parameters: 6 (fx, fy, cx, cy, α, β)
  - FOV: >180°
  - Projection: Extended unified with additional parameter β
  - Use: High-distortion fisheye, improved accuracy over UCM

- **Double Sphere**: Two-sphere projection
  - Parameters: 6 (fx, fy, cx, cy, ξ, α)
  - FOV: >180°
  - Projection: Consecutive projection onto two unit spheres
  - Use: Omnidirectional cameras, best accuracy for extreme FOV

- **F-Theta (FTheta)**: NVIDIA-style polynomial fisheye used in automotive and robotics
  - Parameters: 6 (cx, cy, k1, k2, k3, k4)
  - FOV: Up to 220°
  - Distortion: Polynomial f(θ) = k₁θ + k₂θ² + k₃θ³ + k₄θ⁴
  - Note: No separate focal length — k₁ acts as pixels-per-radian
  - Use: Automotive surround-view cameras, robotics fisheye, NVIDIA DriveWorks

## Converting Between Models

A camera can be moved to another model two ways. Some conversions are exact `From` impls
(Kannala-Brandt → Fisheye62/624, Fisheye62 → Fisheye624). For any other pair,
`convert_camera` fits the target's parameters to the source's rays and reports the
reprojection error in pixels:

A complete, tested example is under [Usage](#camera-converting-between-models).

See the cookbook chapter *Conversion*.

## Camera Model Comparison

| Model | Parameters | FOV Range | Distortion Type | Jacobian Complexity | Primary Use Case |
|-------|-----------|-----------|----------------|---------------------|------------------|
| **Pinhole** | 4 | ~60° | None | Simple | Standard cameras, initial estimates |
| **RadTan** | 9 | ~100° | Radial + Tangential | Medium | OpenCV calibration, most cameras |
| **Kannala-Brandt** | 8 | ~180° | Polynomial on θ | Complex | GoPro, action cameras |
| **Fisheye62** | 12 | ~180° | Polynomial on θ + tangential | Complex | Project Aria |
| **Fisheye624** | 16 | ~180° | Polynomial on θ + tangential + thin prism | Complex | Project Aria, LaMAria |
| **FOV** | 5 | Variable | Atan-based | Medium | SLAM with wide-angle |
| **UCM** | 5 | >90° | Unified sphere | Medium | Catadioptric cameras |
| **EUCM** | 6 | >180° | Extended unified | Medium | High-distortion fisheye |
| **Double Sphere** | 6 | >180° | Two-sphere | Complex | Omnidirectional, best extreme FOV accuracy |
| **F-Theta** | 6 | Up to 220° | Polynomial f(θ) | Complex | Automotive surround-view, NVIDIA DriveWorks |
| **BAL Pinhole** | 6 | ~60° | Radial (k1, k2) | Simple | BAL datasets |
| **BAL Pinhole Strict** | 3 | ~60° | Radial (k1, k2) | Simple | Bundler compatibility |

**Performance Notes:**
- Simpler models (Pinhole, RadTan) have faster Jacobian computation
- Omnidirectional models (UCM, EUCM, DS) require more careful numerical handling
- Double Sphere provides best accuracy for extreme FOV but at higher computational cost

## Model Selection Guide

### By Field of View

**Narrow FOV (<90°)**
- Standard cameras: **Pinhole** (no distortion) or **RadTan** (with distortion)
- OpenCV calibrated: **RadTan**
- BAL datasets: **BAL Pinhole** or **BAL Pinhole Strict**

**Medium FOV (90°-120°)**
- Most cases: **RadTan**
- Wide-angle: **FOV** or **UCM**

**Wide FOV (120°-180°)**
- Fisheye lenses: **Kannala-Brandt**
- Project Aria / LaMAria cameras: **Fisheye624** (or **Fisheye62**)
- Action cameras (GoPro): **Kannala-Brandt**
- SLAM applications: **FOV**

**Extreme FOV (>180°, up to 220°)**
- Automotive/robotics surround-view: **F-Theta**
- Omnidirectional: **EUCM** or **Double Sphere**
- Best accuracy: **Double Sphere** (higher computational cost)
- Good balance: **EUCM**

### By Application

**Bundle Adjustment / SfM:**
- Standard cameras: **RadTan** (OpenCV compatibility)
- Fisheye: **Kannala-Brandt** or **Double Sphere**
- BAL format data: **BAL Pinhole** variants

**Visual SLAM:**
- Standard cameras: **RadTan**
- Wide FOV: **FOV** or **Kannala-Brandt**

**Camera Calibration:**
- Match your calibration tool:
  - OpenCV: **RadTan** or **Kannala-Brandt** (fisheye)
  - Kalibr: **Kannala-Brandt** (called "equidistant" in Kalibr) or **EUCM**
  - Bundler/BAL: **BAL Pinhole Strict**

**Robotics / Autonomous Vehicles:**
- 360° cameras: **Double Sphere** or **EUCM**
- Surround-view fisheye (automotive): **F-Theta** (NVIDIA DriveWorks)
- Fisheye: **Kannala-Brandt**
- Standard: **RadTan**

## Mathematical Background

Coordinate conventions, projection / unprojection equations, and the full Jacobian
derivations live in the [cookbook](https://amin-abouee.github.io/apex-sensor-models/). All models
follow the standard computer vision RDF frame (`+Z` forward) except for the BAL Pinhole
family, which uses the Bundler convention (`-Z` forward).

## Features

- **Three sensor families in one crate**: `camera` (12 projection models), `imu` (preintegration and
  factory-calibration rectification) and `lidar` (point noise, moments, planes, edges, voxel maps,
  registration), all independent of any optimizer.
- **IMU preintegration**: midpoint integration in the body frame at `t0`, the four-component covariance
  of OKVIS2-X, first-order Jacobians with respect to the biases and the 26-DoF hardware calibration,
  and `SE_2(3)` / `SGal(3)` increments.
- **LiDAR math with uncertainty**: per-point range/bearing covariance, mergeable and transformable
  point `Moments`, plane fits whose covariance is propagated from the points, deterministic voxel maps.
- **Analytic Jacobians**: All models provide exact derivatives for:
  - Point Jacobian: ∂(u,v)/∂(x,y,z)
  - Pose Jacobian: ∂(u,v)/∂(pose) for SE(3) optimization
  - Intrinsic Jacobian: ∂(u,v)/∂(camera_params)
  
- **Const Generic Optimization** (in [apex-solver](https://github.com/amin-abouee/apex-solver)'s `ProjectionFactor`): compile-time configuration
  - `BundleAdjustment`: Optimize pose + landmarks (fixed intrinsics)
  - `SelfCalibration`: Optimize pose + landmarks + intrinsics
  - `OnlyPose`: Visual odometry (fixed landmarks and intrinsics)
  - `OnlyLandmarks`: Triangulation (known poses)
  - `OnlyIntrinsics`: Camera calibration (known structure)

- **Type-Safe Parameter Management**
- **Unified CameraModel Trait**
- **Structured Error Handling**: a root `CameraModelError` over per-concern enums with typed variants containing actual parameter values (e.g., `ParamError::FocalLengthNotPositive { fx, fy }`, `ProjectionError::PointBehindCamera { z, min_z }`)
- **Comprehensive Validation**: Runtime checks for focal length finiteness, principal point validity, and model-specific parameter ranges (UCM α∈[0,1], Double Sphere α∈[0,1], EUCM β>0, etc.)
- **Zero-cost abstractions**

## Error Handling

`CameraModelError` is the root error. Each variant transparently wraps one
per-concern enum, so `?` lifts any of them to the root and `source()` walks the
chain. Every variant carries typed fields, never a `String`:

| Enum | Returned by | Variants |
|---|---|---|
| `ParamError` | `new`, `try_from_params`, `TryFrom<&[f64]>`, `validate_params` | `FocalLengthNotPositive`, `FocalLengthNotFinite`, `PrincipalPointNotFinite`, `DistortionNotFinite`, `ParameterOutOfRange`, `ParamCount { model, expected, actual }`, `DistortionVariant { model, expected, actual }`, `UnequalFocalLengths`, `PrincipalPointNotZero`, `ThinPrismNotZero` |
| `ProjectionError` | `project`, `project_batch` (per point) | `PointBehindCamera { z, min_z }`, `PointAtCameraCenter`, `DenominatorTooSmall`, `OutOfDomain { model, z }`, `DistortionFold { radial }` |
| `UnprojectionError` | `unproject` | `PointOutsideImage { x, y }`, `RadiusOutOfDomain`, `NotConverged { iterations, residual }`, `Diverged { theta }`, `SingularJacobian`, `DenominatorTooSmall`, `NonFinitePixel` |
| `EstimationError` | `linear_estimation` | `PointCountMismatch`, `TooFewPoints`, `DegenerateFocalLength`, `SvdSolve`, `InvalidEstimate(ParamError)` |
| `ConversionError` | `convert_camera` | `TooFewRays`, `InvalidInitial(ParamError)`, `InitialCannotProject` |

Projection and unprojection errors are expected outcomes on the hot path: they
are `Copy`, never allocate and are not logged. The checked constructors,
`linear_estimation` and `convert_camera` log their error once with
`tracing::error!` where they reject the input. `TryFrom<&[f64]>` checks the
exact length and validates but does not log, since solvers decode intrinsics
blocks with it on every linearization.

## Installation

```toml
[dependencies]
apex-sensor-models = "0.7.0"
# with Aria factory IMU calibration parsing:
# apex-sensor-models = { version = "0.7.0", features = ["json"] }
```

## Usage

Every Rust block in this README is compiled and run as a doctest (`cargo test --doc`).

### Camera: project and unproject

```rust
use apex_sensor_models::camera::{CameraModel, DistortionModel, PinholeCamera, PinholeParams};
use nalgebra::Vector3;

let pinhole = PinholeParams::new(500.0, 500.0, 320.0, 240.0)?;
let camera = PinholeCamera::new(pinhole, DistortionModel::None)?;

let point_cam = Vector3::new(1.0, 0.5, 2.0); // a point in the camera frame (+Z forward)
let pixel = camera.project(&point_cam)?;
assert!((pixel.x - 570.0).abs() < 1e-9 && (pixel.y - 365.0).abs() < 1e-9);

// A point behind the camera is an error that names the offending values.
assert!(camera.project(&Vector3::new(0.0, 0.0, -1.0)).is_err());

// Unprojection returns a normalized ray through the pixel.
let ray = camera.unproject(&pixel)?;
assert!((ray - point_cam.normalize()).norm() < 1e-9);
# Ok::<(), Box<dyn std::error::Error>>(())
```

### Camera: wide-angle models

```rust
use apex_sensor_models::camera::{CameraModel, FThetaCamera};
use nalgebra::{Vector2, Vector3};

// Parameters: [cx, cy, k1, k2, k3, k4]; k1 acts as the focal length (pixels/radian).
let camera = FThetaCamera::from([640.0, 400.0, 800.0, -0.5, 0.1, -0.01]);

// Points far off the optical axis still project.
let pixel = camera.project(&Vector3::new(2.0, 0.0, 1.0))?; // about 63 degrees off axis
assert!(pixel.x > 640.0);

// The principal point unprojects to the optical axis (Newton-Raphson inverse).
let ray = camera.unproject(&Vector2::new(640.0, 400.0))?;
assert!((ray - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-9);
# Ok::<(), Box<dyn std::error::Error>>(())
```

### Camera: validation

```rust
use apex_sensor_models::camera::{ParamError, PinholeParams};

match PinholeParams::new(-500.0, 500.0, 320.0, 240.0) {
    Err(ParamError::FocalLengthNotPositive { fx, fy }) => {
        assert_eq!((fx, fy), (-500.0, 500.0)); // the error carries the actual values
    }
    other => panic!("expected a focal length error, got {other:?}"),
}
```

### Camera: analytic Jacobians

```rust
use apex_manifolds::se3::SE3;
use apex_sensor_models::camera::{CameraModel, DistortionModel, PinholeParams, RadTanCamera};
use nalgebra::Vector3;

let camera = RadTanCamera::new(
    PinholeParams::new(500.0, 500.0, 320.0, 240.0)?,
    DistortionModel::BrownConrady { k1: -0.2, k2: 0.1, p1: 0.0, p2: 0.0, k3: 0.0 },
)?;

// d(pixel)/d(point), and the pose Jacobian as a pair (J_uv_pcam, J_pcam_pose);
// multiply them for the 2x6 d(pixel)/d(pose). The pose is world-to-camera, right perturbation.
let (j_uv_pcam, j_pcam_pose) = camera.jacobian_pose(&Vector3::new(1.0, 2.0, 5.0), &SE3::identity());
let j_pose = j_uv_pcam * j_pcam_pose;
assert_eq!(j_pose.shape(), (2, 6));

// d(pixel)/d(intrinsics), for self-calibration.
let _j_intrinsics = camera.jacobian_intrinsics(&Vector3::new(1.0, 0.5, 2.0));
# Ok::<(), Box<dyn std::error::Error>>(())
```

### Camera: converting between models

```rust
use apex_sensor_models::camera::{
    convert_camera, CameraModel, ConversionOptions, DistortionModel, Fisheye624Camera,
    KannalaBrandtCamera, PinholeParams,
};

// A Kannala-Brandt camera, written as the Fisheye624 it is exactly.
let kb = KannalaBrandtCamera::new(
    PinholeParams::new(280.0, 280.0, 320.0, 240.0)?,
    DistortionModel::KannalaBrandt { k1: 0.02, k2: -0.01, k3: 0.003, k4: -0.0004 },
)?;
let guess = Fisheye624Camera::new(
    kb.get_pinhole_params(),
    DistortionModel::Fisheye624 { k: [0.0; 6], p: [0.0; 2], s: [0.0; 4] },
)?;
let (fitted, report) = convert_camera(&kb, &guess, 640, 480, &ConversionOptions::default())?;
assert!(report.rms_px < 1e-6); // the report says how good the fit is, in pixels
assert_eq!(fitted.get_model_name(), "fisheye624");
# Ok::<(), Box<dyn std::error::Error>>(())
```

### IMU: preintegration between two keyframes

```rust
use apex_sensor_models::imu::{
    ImuMeasurement, ImuParameters, ImuPreintegration, ImuSensorReadings, SpeedAndBias,
};
use nalgebra::Vector3;

// A stationary IMU at 200 Hz for 0.2 s: no rotation, specific force of 9.81 m/s^2 along +Z.
let reading = ImuSensorReadings {
    gyroscopes: Vector3::zeros(),
    accelerometers: Vector3::new(0.0, 0.0, 9.81),
};
let samples: Vec<ImuMeasurement> =
    (0..=40).map(|k| ImuMeasurement::new(0.005 * k as f64, reading)).collect();

// Velocity (3), gyroscope bias (3) and accelerometer bias (3) at the linearization point.
let state = SpeedAndBias::zeros();
let preint = ImuPreintegration::try_new(samples, ImuParameters::default(), 0.0, 0.2, &state)?;

assert!((preint.delta_t() - 0.2).abs() < 1e-12);
let _delta = preint.delta_se23(); // the SE_2(3) increment the solver's IMU factors consume
let _cov = preint.p_delta(); // its covariance
let _dv_dba = preint.dv_db_a(); // first-order correction for an accelerometer bias change

// A backwards interval is rejected instead of silently integrating nothing.
assert!(
    ImuPreintegration::try_new(Vec::<ImuMeasurement>::new(), ImuParameters::default(), 0.2, 0.0, &state)
        .is_err()
);
# Ok::<(), Box<dyn std::error::Error>>(())
```

Aria factory calibration is rectified with `ImuRectification::parse` (the `json` feature) and
`ImuChannelRectifier`; see the cookbook chapter *IMU*.

### LiDAR: plane fitting with uncertainty

```rust
use apex_sensor_models::lidar::{fit_plane, point_covariance};
use nalgebra::Vector3;

// A 5 x 5 patch of the plane z = 2, seen from the sensor at the origin.
let points: Vec<Vector3<f64>> = (0..5)
    .flat_map(|i| (0..5).map(move |j| Vector3::new(1.0 + 0.25 * i as f64, 1.0 + 0.25 * j as f64, 2.0)))
    .collect();

// Range noise acts along each ray and bearing noise across it, so far points are less certain.
let covariances: Vec<_> = points
    .iter()
    .map(|p| point_covariance(p, 0.02, 0.002).ok_or("point at the sensor origin"))
    .collect::<Result<_, _>>()?;

let plane = fit_plane(&points, &covariances)?;
assert!(plane.normal.z.abs() > 0.999); // normal along z (sign is arbitrary)
assert_eq!(plane.count, 25);
let _covariance_of_normal_and_centroid = plane.covariance; // 6 x 6
# Ok::<(), Box<dyn std::error::Error>>(())
```

### LiDAR: closed-form alignment

```rust
use apex_sensor_models::lidar::align_kabsch;
use nalgebra::{Rotation3, Vector3};

let src = vec![
    Vector3::new(1.0, 0.0, 0.0),
    Vector3::new(0.0, 2.0, 0.0),
    Vector3::new(0.0, 0.0, 3.0),
    Vector3::new(1.0, 1.0, 1.0),
];
let rotation = Rotation3::from_axis_angle(&Vector3::z_axis(), 0.3);
let translation = Vector3::new(0.5, -0.2, 1.0);
let dst: Vec<_> = src.iter().map(|p| rotation * p + translation).collect();

let (r, t, scale) = align_kabsch(&src, &dst, false)?;
assert!((r - rotation.matrix()).norm() < 1e-9);
assert!((t - translation).norm() < 1e-9);
assert!((scale - 1.0).abs() < 1e-12);
# Ok::<(), Box<dyn std::error::Error>>(())
```

### Using these models in an optimizer

This crate carries sensor parameters and sensor-side math only. The projection, IMU, LiDAR and
other factors that turn them into residuals, including the bundle-adjustment type-state aliases
(`BundleAdjustment`, `SelfCalibration`, `OnlyPose`, ...), live in
[apex-solver](https://github.com/amin-abouee/apex-solver).

## Dependencies

- `nalgebra`: Linear algebra primitives
- `apex-manifolds`: SE(3) pose representation and Lie group operations
- `rayon`, `thiserror`, `tracing`; `serde` and `serde_json` only with the `json` feature

## References

The full bibliography (primary, academic, and survey references) lives in the
[cookbook references page](https://amin-abouee.github.io/apex-sensor-models/references.html).


## License

Apache-2.0
