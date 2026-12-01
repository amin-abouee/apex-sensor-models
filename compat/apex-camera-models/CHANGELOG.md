# Changelog

## [0.5.1] - 2026-12-02

### Changed
- Deprecated: the crate was renamed to [`apex-sensor-models`](https://crates.io/crates/apex-sensor-models).
  This release re-exports `apex_sensor_models::camera::*` so code written against 0.5.0 keeps compiling,
  and the types are the same as `apex-sensor-models`'s. It prints a deprecation notice when built. No
  further releases are planned.

Earlier versions (0.1.0 to 0.5.0) are documented in the
[apex-sensor-models changelog](https://github.com/amin-abouee/apex-sensor-models/blob/main/CHANGELOG.md).
