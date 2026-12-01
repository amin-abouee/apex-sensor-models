//! **Deprecated: `apex-camera-models` was renamed to
//! [`apex-sensor-models`](https://crates.io/crates/apex-sensor-models).**
//!
//! This release only re-exports the camera models of `apex-sensor-models` (its `camera` module), so code
//! written against `apex-camera-models` 0.5 keeps compiling and now uses the very same types. Please
//! migrate:
//!
//! ```toml
//! # before
//! apex-camera-models = "0.5"
//! # after
//! apex-sensor-models = "0.6"
//! ```
//!
//! ```text
//! use apex_camera_models::PinholeCamera;          // before
//! use apex_sensor_models::camera::PinholeCamera;  // after
//! ```
//!
//! `apex-sensor-models` also carries IMU preintegration and LiDAR point-cloud math. No further releases of
//! `apex-camera-models` are planned.

pub use apex_sensor_models::camera::*;
