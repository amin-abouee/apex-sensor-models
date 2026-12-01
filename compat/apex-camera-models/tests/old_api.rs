//! The 0.5.0 public surface of `apex-camera-models` must still resolve through the shim, and the
//! types must be the very same as `apex-sensor-models`'s.

use apex_camera_models::{
    BALPinholeCameraStrict, CameraModel, CameraModelError, ConversionOptions, DistortionModel,
    DoubleSphereCamera, EucmCamera, FThetaCamera, Fisheye62Camera, Fisheye624Camera, FovCamera,
    KannalaBrandtCamera, ParamError, PinholeCamera, PinholeParams, RadTanCamera, UcmCamera,
    convert_camera,
};
use nalgebra::Vector3;

type TestResult = Result<(), Box<dyn std::error::Error>>;

#[test]
fn the_old_root_items_resolve_and_work() -> TestResult {
    let pinhole = PinholeParams::new(500.0, 500.0, 320.0, 240.0)?;
    let camera = PinholeCamera::new(pinhole, DistortionModel::None)?;
    let pixel = camera.project(&Vector3::new(1.0, 0.5, 2.0))?;
    assert!((pixel.x - 570.0).abs() < 1e-9 && (pixel.y - 365.0).abs() < 1e-9);
    assert!(matches!(
        PinholeParams::new(-1.0, 1.0, 0.0, 0.0),
        Err(ParamError::FocalLengthNotPositive { .. })
    ));
    Ok(())
}

#[test]
fn the_old_modules_resolve() -> TestResult {
    let _: Option<apex_camera_models::error::CameraModelError> = None;
    let _: Option<apex_camera_models::pinhole::PinholeCamera> = None;
    let _: Option<apex_camera_models::rad_tan::RadTanCamera> = None;
    let _: Option<apex_camera_models::kannala_brandt::KannalaBrandtCamera> = None;
    let _: Option<apex_camera_models::convert::ConversionOptions> = None;
    Ok(())
}

#[test]
fn every_model_type_resolves() {
    fn named<T>() -> &'static str {
        std::any::type_name::<T>()
    }
    let names = [
        named::<BALPinholeCameraStrict>(),
        named::<DoubleSphereCamera>(),
        named::<EucmCamera>(),
        named::<FThetaCamera>(),
        named::<Fisheye62Camera>(),
        named::<Fisheye624Camera>(),
        named::<FovCamera>(),
        named::<KannalaBrandtCamera>(),
        named::<RadTanCamera>(),
        named::<UcmCamera>(),
    ];
    assert!(names.iter().all(|n| n.contains("apex_sensor_models")));
    let _ = (
        convert_camera::<PinholeCamera, PinholeCamera>,
        ConversionOptions::default(),
    );
}

#[test]
fn the_types_are_the_same_as_apex_sensor_models() {
    fn same<T>(_: &T, _: &T) {}
    let a: Option<PinholeCamera> = None;
    let b: Option<apex_sensor_models::camera::PinholeCamera> = None;
    same(&a, &b);
    let e: Option<CameraModelError> = None;
    let f: Option<apex_sensor_models::camera::CameraModelError> = None;
    same(&e, &f);
}
