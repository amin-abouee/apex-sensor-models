#import "/book.typ": *
#show: book-page.with(title: "Radial-Tangential (Brown-Conrady)")

= Radial-Tangential (Brown-Conrady)

The OpenCV / Brown-Conrady distortion model. It augments the pinhole camera with a third-order #strong[radial] polynomial ($k_1 , k_2 , k_3$) plus two #strong[tangential] (decentring) coefficients ($p_1 , p_2$). It is the default calibration model for most narrow-to-moderate field-of-view cameras.

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$f_x$], [Focal length, $x$], [pixels], [$f_x > 0$, finite],
  [$f_y$], [Focal length, $y$], [pixels], [$f_y > 0$, finite],
  [$c_x$], [Principal point, $x$], [pixels], [finite],
  [$c_y$], [Principal point, $y$], [pixels], [finite],
  [$k_1 , k_2 , k_3$], [Radial distortion], [—], [finite],
  [$p_1 , p_2$], [Tangential distortion], [—], [finite],
)

Total: #strong[9 parameters], in the order $[f_x , f_y , c_x , c_y , k_1 , k_2 , p_1 , p_2 , k_3 ]$.

== Projection

Start from the normalised coordinates $x' = x/z$, $y' = y/z$ and their squared radius $r^2 = (x')^2 + (y')^2$. The #strong[radial factor] and #strong[tangential correction] are

$ r' = 1 + k_1 r^2 + k_2 r^4 + k_3 r^6 , $

$ delta _x = 2 p_1 x' y' + p_2 (r^2 + 2 (x')^2 ), wide delta _y = p_1 (r^2 + 2 (y')^2 ) + 2 p_2 x' y' . $

Writing the distorted retinal point as $(m_x , m_y ) = (r' x' + delta _x , med r' y' + delta _y )$, the pixel is

$ u & = f_x thin m_x + c_x , \ v & = f_y thin m_y + c_y . $

#strong[Validity.] The depth must satisfy $z >= epsilon _g$, else `PointBehindCamera`. In addition, extreme radial coefficients can drive the radial factor non-positive; if $r' <= epsilon _g$ the model is no longer monotonic in $r$ and the point is rejected with `PointOutsideImage`.

== Inverse Projection <rad-tan--unprojection>

#strong[Iterative.] The forward map is a degree-6 polynomial in $(x', y')$, so the inverse has no closed form. Given the distorted target $(m_x , m_y ) = ( thin (u - c_x )/f_x , med (v - c_y )/f_y thin )$, the crate runs Newton-Raphson on the 2-D residual $bold(g) (x', y') = (r' x' + delta _x - m_x , med r' y' + delta _y - m_y )$, starting from $(x', y') = (m_x , m_y )$ and inverting the analytic $2 times 2$ Jacobian $partial bold(g) / partial (x', y')$ at each step (up to 100 iterations). Once $(x', y')$ has converged, the unit ray is

$ bold(r) = frac(1, sqrt((x')^2 + (y')^2 + 1)) mat(delim: "[", x'; y'; 1) . $

#strong[Validity.] A singular step Jacobian ($| det | < epsilon _g$) or failure to converge within 100 iterations raises `UnprojectionError::SingularJacobian` or `NotConverged`. Real solutions exist only for moderate distortion.

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian <rad-tan--jacobians>

The point Jacobian is the chain rule through the normalised coordinates, the radial factor, and the tangential correction. With $(m_x , m_y ) = (r' x' + delta _x , med r' y' + delta _y )$,

$ frac(partial (u, v), partial (x, y, z)) = mat(delim: "[", f_x thin partial _x m_x , f_x thin partial _y m_x , -f_x thin m_x / z; f_y thin partial _x m_y , f_y thin partial _y m_y , -f_y thin m_y / z) , $

where $partial _x , partial _y$ denote the partials with respect to the normalised coordinates $(x', y')$ (the standard derivatives of the Brown-Conrady polynomial), and the $z$ column follows from $partial x'/ partial z = -x'/z$.

== Intrinsic Jacobian

With parameter order $[f_x , f_y , c_x , c_y , k_1 , k_2 , p_1 , p_2 , k_3 ]$ and the distorted retinal point $(m_x , m_y )$,

$ frac(partial (u, v), partial (f_x , f_y , c_x , c_y , k_1 , k_2 , p_1 , p_2 , k_3 )) = mat(delim: "[", m_x , 0, 1, 0, f_x x' r^2 , f_x x' r^4 , 2 f_x x' y', f_x (r^2 + 2 (x')^2 ), f_x x' r^6 ; 0, m_y , 0, 1, f_y y' r^2 , f_y y' r^4 , f_y (r^2 + 2 (y')^2 ), 2 f_y x' y', f_y y' r^6 ) . $

The first four columns are the pinhole form with respect to the distorted coordinates $(m_x , m_y )$.

== Linear Estimation

A linear least-squares estimate of the radial coefficients $k_1 , k_2 , k_3$ is available (the tangential $p_1 , p_2$ are initialised to zero). For each correspondence, form the undistorted pinhole prediction $u_0 = f_x x' + c_x$, $v_0 = f_y y' + c_y$; the residual is linear in the $k_i$:

$ mat(delim: "[", u - u_0 ; v - v_0 ) = mat(delim: "[", f_x x' r^2 , f_x x' r^4 , f_x x' r^6 ; f_y y' r^2 , f_y y' r^4 , f_y y' r^6 ) mat(delim: "[", k_1 ; k_2 ; k_3 ) . $

Stack the two rows across all correspondences and solve by SVD. #strong[At least 3 correspondences] are required.

== Example

```rust
use apex_sensor_models::camera::{RadTanCamera, PinholeParams, DistortionModel};

let pinhole = PinholeParams::new(500.0, 500.0, 320.0, 240.0)?;
let distortion = DistortionModel::BrownConrady {
    k1: -0.2, k2: 0.1, p1: 0.0, p2: 0.0, k3: 0.0,
};
let camera = RadTanCamera::new(pinhole, distortion)?;
# Ok::<(), apex_sensor_models::camera::CameraModelError>(())
```

== References

- Brown, D. C. (1966). #emph[Decentering Distortion of Lenses]. Photogrammetric Engineering 32(3), 444–462.
- Brown, D. C. (1971). #emph[Close-Range Camera Calibration]. Photogrammetric Engineering 37(8), 855–866.
- Conrady, A. E. (1919). #emph[Decentred Lens-Systems]. Monthly Notices of the Royal Astronomical Society 79(5), 384–390.
- OpenCV Camera Calibration and 3D Reconstruction — `cv::calibrateCamera` documentation.
