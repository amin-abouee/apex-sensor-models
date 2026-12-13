#import "/book.typ": *
#show: book-page.with(title: "Fisheye624 (Project Aria)")

= Fisheye624 (Project Aria)

The fisheye model of every Project Aria SLAM and RGB camera, and so of the LaMAria dataset, where it is called `RAD_TAN_THIN_PRISM_FISHEYE`. A #cross-link("/src/kannala-brandt.typ")[Kannala-Brandt]-style polynomial in the #strong[incidence angle] $theta$, with six radial terms instead of four, followed by #strong[tangential] and #strong[thin-prism] corrections. The name reads off the parameters: 6 radial, 2 tangential, 4 thin-prism.

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$f_x , f_y$], [Focal lengths], [pixels], [$> 0$, finite],
  [$c_x , c_y$], [Principal point], [pixels], [finite],
  [$k_0 dots.h k_5$], [Radial coefficients], [—], [finite],
  [$p_0 , p_1$], [Tangential coefficients], [—], [finite],
  [$s_0 dots.h s_3$], [Thin-prism coefficients], [—], [finite],
)

Total: #strong[16 parameters], in the order $[f_x , f_y , c_x , c_y , k_0 dots.h k_5 , p_0 , p_1 , s_0 dots.h s_3 ]$. This is also the layout of LaMAria's calibration files.

#strong[Aria's own vector] has one focal length and 15 entries, $[f, c_x , c_y , k_0 dots.h k_5 , p_0 , p_1 , s_0 dots.h s_3 ]$. It is the special case $f_x = f_y$: `Fisheye624Camera::from_aria_params` reads it and `to_aria_params` writes it (an error if $f_x != f_y$).

== Projection

With $rho = sqrt(x^2 + y^2)$ and $theta = atan2 ( rho , z)$:

$ R( theta ) = theta + k_0 theta ^3 + k_1 theta ^5 + k_2 theta ^7 + k_3 theta ^9 + k_4 theta ^(11) + k_5 theta ^(13) , wide mat(delim: "[", x_r ; y_r ) = frac(R( theta ), rho) mat(delim: "[", x; y) . $

With $r_d ^2 = x_r ^2 + y_r ^2$, the two corrections are

$ bold(t) = mat(delim: "[", p_0 (2 x_r ^2 + r_d ^2 ) + 2 p_1 x_r y_r ; p_1 (2 y_r ^2 + r_d ^2 ) + 2 p_0 x_r y_r ) , wide bold(s) = mat(delim: "[", s_0 r_d ^2 + s_1 r_d ^4 ; s_2 r_d ^2 + s_3 r_d ^4 ) , $

and the pixel is

$ u & = f_x (x_r + t_x + s_x ) + c_x , \ v & = f_y (y_r + t_y + s_y ) + c_y . $

#strong[Validity.] $z >= epsilon _g$, else `PointBehindCamera`. On the axis ($rho < epsilon _g$) $R( theta )/ rho arrow.r 1/z$, so the point lands on the principal point.

== Inverse Projection

Two Newton iterations, as in the reference implementation.

+ #strong[Undo the corrections.] With $bold(m) = ((u - c_x )/f_x , (v - c_y )/f_y )$, solve $bold(xi) + bold(t) ( bold(xi) ) + bold(s) ( bold(xi) ) = bold(m)$ for $bold(xi) = (x_r , y_r )$, started at $bold(m)$, with the $2 times 2$ Jacobian of the corrections.
+ #strong[Undo the radial polynomial.] Solve $R( theta ) = norm(bold(xi))$ by Newton on $R'( theta ) = 1 + sum _i (2i + 3) k_i theta ^(2i + 2)$, started at $norm(bold(xi))$. If Newton does not converge, bisection on $[0, pi /2)$ is tried before giving up.

The unit ray is $( sin theta thin bold(xi) /norm(bold(xi)), cos theta )$.

A pixel whose angle would reach $pi /2$ is #strong[rejected] with `UnprojectionError::RadiusOutOfDomain`, never clamped: the model ends there, and `project` needs $z >= epsilon _g$.

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian

With $g = R( theta )/ rho$ and $bold(xi) = g thin (x, y)$,

$ frac(partial bold(xi), partial bold(p)) = g mat(delim: "[", 1, 0, 0; 0, 1, 0) + mat(delim: "[", x; y) nabla g^(top) , wide nabla g = frac(R'( theta ), rho) nabla theta - frac(R( theta ), rho ^2) nabla rho , $

with $nabla theta = ( frac("zx", rho ( rho ^2 +z^2 )) , frac("zy", rho ( rho ^2 +z^2 )) , - frac(rho, rho ^2 +z^2) )$ and $nabla rho = (x/ rho , y/ rho , 0)$. The pixel Jacobian is $diag (f_x , f_y ) thin (I + partial ( bold(t) + bold(s) )/ partial bold(xi) ) thin partial bold(xi) / partial bold(p)$, where

$ frac(partial ( bold(t) + bold(s) ), partial bold(xi)) = mat(delim: "[", 6 p_0 x_r + 2 p_1 y_r + 2 x_r (s_0 + 2 s_1 r_d ^2 ), 2 p_0 y_r + 2 p_1 x_r + 2 y_r (s_0 + 2 s_1 r_d ^2 ); 2 p_1 x_r + 2 p_0 y_r + 2 x_r (s_2 + 2 s_3 r_d ^2 ), 6 p_1 y_r + 2 p_0 x_r + 2 y_r (s_2 + 2 s_3 r_d ^2 )) . $

On the axis the limit $partial bold(xi) / partial bold(p) = [ thin 1/z, 0, -x/z^2 ; 0, 1/z, -y/z^2 thin ]$ is used.

== Intrinsic Jacobian

Columns follow the parameter order. With $bold(d) = bold(xi) + bold(t) + bold(s)$:

#table(
  columns: (auto, auto),
  table.header([Column], [$partial (u, v)$]),
  [$f_x , f_y$], [$(d_x , 0), (0, d_y )$],
  [$c_x , c_y$], [$(1, 0), (0, 1)$],
  [$k_i$], [$diag (f_x , f_y ) thin (I + partial ( bold(t) + bold(s) )/ partial bold(xi) ) theta ^(2i+3) thin (x, y)/ rho$],
  [$p_0$], [$(f_x (2 x_r ^2 + r_d ^2 ), f_y thin 2 x_r y_r )$],
  [$p_1$], [$(f_x thin 2 x_r y_r , f_y (2 y_r ^2 + r_d ^2 ))$],
  [$s_0 , s_1$], [$(f_x r_d ^2 , 0), (f_x r_d ^4 , 0)$],
  [$s_2 , s_3$], [$(0, f_y r_d ^2 ), (0, f_y r_d ^4 )$],
)

== Linear Estimation

Not provided. `Fisheye624Camera` has no `linear_estimation`; use #cross-link("/src/conversion.typ")[Conversion], which fits the model with Levenberg-Marquardt over the analytic `jacobian_intrinsics` above.

With the radial coefficients and focal lengths fixed, the pixel is linear in $(p_0 , p_1 , s_0 dots.h s_3 )$ and $(c_x , c_y )$; with the distortion fixed it is linear in $(f_x , f_y , c_x , c_y )$. The crate does not expose that alternating step.

== Example

```rust
use apex_sensor_models::camera::{CameraModel, Fisheye624Camera};
use nalgebra::Vector3;

// LaMAria's 16-entry layout: fx fy cx cy k0..k5 p0 p1 s0..s3.
let camera = Fisheye624Camera::try_from(&params[..])?;
let pixel = camera.project(&Vector3::new(0.3, -0.2, 1.0))?;
let ray = camera.unproject(&pixel)?;            // back to the unit ray
let j = camera.jacobian_intrinsics(&Vector3::new(0.3, -0.2, 1.0));  // 2 x 16
```

== References

The model, its parameter order and the two Newton inversions are Meta's Project Aria models:

- #link("https://facebookresearch.github.io/projectaria_tools/docs/tech_insights/camera_intrinsic_models")[Camera intrinsic models], Project Aria documentation.
- `core/calibration/camera_projections/FisheyeRadTanThinPrism.h` (`Fisheye624 = FisheyeRadTanThinPrism<6, true, true, true>`), in #link("https://github.com/facebookresearch/projectaria_tools")[facebookresearch/projectaria\_tools].
- Kannala, J. & Brandt, S. S. (2006). #emph[A Generic Camera Model and Calibration Method for Conventional, Wide-Angle, and Fish-Eye Lenses]. IEEE TPAMI 28(8), 1335–1340.

This crate is an independent implementation with analytic Jacobians. Its tests compare projection against values computed from the reference's formulas, the Jacobians against central differences, and the whole model against Kannala-Brandt where the two coincide.
