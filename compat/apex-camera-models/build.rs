//! Prints the deprecation notice when the crate is built as a dependency.

fn main() {
    println!(
        "cargo::warning=apex-camera-models is deprecated and was renamed to apex-sensor-models \
         (use `apex-sensor-models = \"0.6\"` and `apex_sensor_models::camera::*`)"
    );
}
