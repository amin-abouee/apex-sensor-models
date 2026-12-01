//! Sensor models for robotics and SLAM: cameras, IMU and LiDAR.
//!
//! This crate has no dependency on the optimizer; it only carries sensor
//! parameters, measurement types and sensor-side math.

pub mod camera;
pub mod imu;
pub mod lidar;

/// Compiles and runs every Rust example in the README as a doctest.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;
