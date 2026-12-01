# apex-camera-models — deprecated, renamed to apex-sensor-models

> **This crate has been renamed to [`apex-sensor-models`](https://crates.io/crates/apex-sensor-models).**
> `apex-camera-models` 0.5.1 is a compatibility release: it only re-exports the camera models of
> `apex-sensor-models`, so existing code keeps compiling. No further releases are planned.

## Migrate

```toml
# before
apex-camera-models = "0.5"

# after
apex-sensor-models = "0.6"
```

```rust,ignore
use apex_camera_models::PinholeCamera;          // before
use apex_sensor_models::camera::PinholeCamera;  // after
```

The camera models are unchanged; they now live in the `camera` module. `apex-sensor-models` also provides
IMU preintegration and LiDAR point-cloud math, and continues this crate's version line (0.5.0 → 0.6.0).

- Crate: <https://crates.io/crates/apex-sensor-models>
- Repository: <https://github.com/amin-abouee/apex-sensor-models>
- Documentation: <https://docs.rs/apex-sensor-models>

## What this release does

`apex-camera-models` 0.5.1 depends on `apex-sensor-models` 0.6 and contains one line,
`pub use apex_sensor_models::camera::*;`. The types are identical to the ones in `apex-sensor-models`, so
a build that ends up with both crates gets one set of types, not two. Building it prints a deprecation
warning.

## License

Apache-2.0
