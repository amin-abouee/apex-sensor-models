#import "/book.typ": *
#show: book-page.with(title: "Field-of-View (FOV)")

= Field-of-View (FOV)

Devernay & Faugeras (2001). A single scalar $omega$ controls the amount of distortion. The projection is an arctangent of the lateral distance scaled by $tan ( omega /2)$, which gives near-uniform angular resolution around the optical axis and a graceful saturation at the edges of a wide lens. It is popular in visual-SLAM stacks that need a wide lens without a higher-order polynomial.

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$f_x$], [Focal length, $x$], [pixels], [$f_x > 0$, finite],
  [$f_y$], [Focal length, $y$], [pixels], [$f_y > 0$, finite],
  [$c_x$], [Principal point, $x$], [pixels], [finite],
  [$c_y$], [Principal point, $y$], [pixels], [finite],
  [$omega$], [Field-of-view parameter], [rad], [$0 < omega <= pi$],
)

Total: #strong[5 parameters], in the order $[f_x , f_y , c_x , c_y , omega ]$.

== Projection

With the lateral radius $r = sqrt(x^2 + y^2)$, define the auxiliary angle argument $psi = frac(2 tan ( omega /2) thin r, z)$. The distortion scale is

$ r_d = cases(frac(arctan psi, omega thin r) , & r >= epsilon _g ,, frac(2 tan ( omega /2), omega) , & r < epsilon _g ,) $

and the pixel is

$ u & = f_x thin r_d thin x + c_x , \ v & = f_y thin r_d thin y + c_y , $

where $r_d$ already carries the $1/r$ factor, so it multiplies $x$ and $y$ directly.

#strong[Validity.] The depth must satisfy $z >= epsilon _g$, else `ProjectionError::OutOfDomain`. The parameter is constrained to $0 < omega <= pi$ (the map degenerates at $omega = 0$ and saturates beyond $pi$); the on-axis case $r < epsilon _g$ uses the finite limit above.

== Inverse Projection <fov--unprojection>

Given $m_x = (u - c_x )/f_x$, $m_y = (v - c_y )/f_y$ and $r_d = sqrt(m_x ^2 + m_y ^2)$, invert the arctangent to recover the undistorted radius $r_u = frac(tan (r_d thin omega ), 2 tan ( omega /2))$. With $s = sqrt(1 + r_u ^2)$ the unit ray is

$ bold(r) = mat(delim: "[", frac(m_x thin r_u , r_d thin s); frac(m_y thin r_u , r_d thin s); frac(1, s)) . $

#strong[Validity.] If $r_d < epsilon _g$ the ray is exactly $(0, 0, 1)$. The inverse is otherwise closed-form on $r_d thin omega < pi /2$ (where $tan$ stays finite).

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian <fov--jacobians>

The $2 times 3$ point Jacobian is the chain rule on the forward map, whose main dependencies are $partial r_d / partial r$ and $partial r_d / partial z$ through $psi = 2 tan ( omega /2) thin r / z$. The exact assembled expression is implemented in the crate.

== Intrinsic Jacobian

With parameter order $[f_x , f_y , c_x , c_y , omega ]$, the linear columns match the pinhole form (with respect to $r_d x$ and $r_d y$), and the $omega$ column follows from

$ frac(partial r_d, partial omega) = frac(1, omega) ( frac(psi, 1 + psi ^2) thin frac(partial psi, partial omega) - frac(arctan psi, omega) ) frac(1, r) , $

evaluated per pixel (the complete expression is in the implementation).

== Linear Estimation

#strong[Not] a closed-form linear system — the dependence on $omega$ is non-linear. The implementation runs a 1-D grid search over $omega in brace.l 0.10, 0.11, dots.h , 2.99 brace.r$ rad, picks the value minimising the mean reprojection error, and assigns it to the camera. #strong[At least 2 correspondences] are required.

== Example

```rust
use apex_sensor_models::camera::{FovCamera, PinholeParams, DistortionModel};

let pinhole = PinholeParams::new(300.0, 300.0, 320.0, 240.0)?;
let distortion = DistortionModel::FOV { w: 1.0 };
let camera = FovCamera::new(pinhole, distortion)?;
# Ok::<(), apex_sensor_models::camera::CameraModelError>(())
```

== References

- Devernay, F. & Faugeras, O. (2001). #emph[Straight Lines Have to Be Straight: Automatic Calibration and Removal of Distortion from Scenes of Structured Environments]. Machine Vision and Applications 13(1), 14–24.
