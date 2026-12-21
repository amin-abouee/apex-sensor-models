#import "/book.typ": *
#show: book-page.with(title: "BAL Pinhole")

= BAL Pinhole

The "Bundle Adjustment in the Large" pinhole variant used by Bundler, Ceres, and GTSAM. Two differences from the standard pinhole model:

+ The camera looks down the #strong[$-Z$ axis] — the world is in front of the camera when $z < 0$.
+ The intrinsic vector is reduced to #strong[3] scalars in the strict form: a single focal length $f = f_x = f_y$, a radial pair $k_1 , k_2$, and a fixed principal point at the image origin ($c_x = c_y = 0$). This is the BAL dataset parameterisation, enforced by `BALPinholeCameraStrict::new`.

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$f$], [Shared focal length], [pixels], [$f > 0$, finite],
  [$k_1$], [Radial distortion (2nd order)], [—], [finite],
  [$k_2$], [Radial distortion (4th order)], [—], [finite],
)

Total: #strong[3 parameters], in the order $[f, k_1 , k_2 ]$. The strict form additionally requires $|f_x - f_y | <= 10^(-10)$ and $|c_x |, |c_y | <= 10^(-10)$, and accepts only `DistortionModel::Radial { k1, k2 }`.

== Projection

Because the camera looks down $-Z$, divide by $w = -z > 0$ to get the normalised coordinates $x' = x/(-z)$, $y' = y/(-z)$ and their squared radius $r^2 = (x')^2 + (y')^2$. The radial factor and pixel are

$ D = 1 + k_1 r^2 + k_2 r^4 . $

$ u & = f thin D thin x', \ v & = f thin D thin y' . $

There is no $c_x , c_y$ offset — the principal point sits at the image origin.

#strong[Validity.] The point must be in front of the camera under the BAL convention: $z < - epsilon _g$ (`MIN_DEPTH`); a depth failing this raises `ProjectionError::OutOfDomain`.

== Inverse Projection <bal-pinhole--unprojection>

#strong[Iterative] (fixed point). From $x_d = u/f$, $y_d = v/f$, initialise $(x', y') = (x_d , y_d )$ and iterate $x' = x_d / D$, $y' = y_d / D$ five times, re-evaluating $D = 1 + k_1 r^2 + k_2 r^4$ each pass. With $s = sqrt(1 + (x')^2 + (y')^2)$ the unit ray points down $-Z$:

$ bold(r) = frac(1, s) mat(delim: "[", x'; y'; -1) . $

#strong[Validity.] None beyond the fixed number of iterations; the radial inverse is well conditioned for the small BAL distortion coefficients.

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian <bal-pinhole--jacobians>

Let $s = 1/(-z) = 1/w$, $D' = k_1 + 2 k_2 r^2$, and the $2 times 2$ retinal block

$ J_2 = frac(partial (x_d , y_d ), partial (x', y')) = mat(delim: "[", D + 2 D' (x')^2 , 2 D' x' y'; 2 D' x' y', D + 2 D' (y')^2 ) , $

where $(x_d , y_d ) = (D x', thin D y')$ is the distorted retinal point. Since $partial x'/ partial x = s$ and $partial x'/ partial z = x' s$ (and likewise for $y'$), the $2 times 3$ point Jacobian is

$ frac(partial (u, v), partial (x, y, z)) = f thin s [ med J_2 e_x med med mid(|) med med J_2 e_y med med mid(|) med med J_2 mat(delim: "[", x'; y') ], $

i.e. the first two columns are $f s$ times the columns of $J_2$, and the $z$ column is $f s thin J_2 (x', y')^ top$ (positive sign, because the chain rule runs through $w = -z$).

== Intrinsic Jacobian

With parameter order $[f, k_1 , k_2 ]$,

$ frac(partial (u, v), partial (f, k_1 , k_2 )) = mat(delim: "[", D x', f thin x' thin r^2 , f thin x' thin r^4 ; D y', f thin y' thin r^2 , f thin y' thin r^4 ) . $

== Linear Estimation

Not provided. BAL-format datasets ship with pre-calibrated $f, k_1 , k_2$; the strict form is a drop-in replacement, not a calibrator.

== Example

```rust
use apex_sensor_models::camera::{BALPinholeCameraStrict, PinholeParams, DistortionModel};

let pinhole = PinholeParams::new(500.0, 500.0, 0.0, 0.0)?;
let distortion = DistortionModel::Radial { k1: -0.1, k2: 0.01 };
let camera = BALPinholeCameraStrict::new(pinhole, distortion)?;
# Ok::<(), apex_sensor_models::camera::CameraModelError>(())
```

== References

- Snavely, N., Seitz, S. M. & Szeliski, R. (2006). #emph[Photo Tourism: Exploring Photo Collections in 3D]. ACM SIGGRAPH 2006.
- Agarwal, S., Snavely, N., Simon, I., Seitz, S. M. & Szeliski, R. (2009). #emph[Building Rome in a Day]. ICCV 2009.
