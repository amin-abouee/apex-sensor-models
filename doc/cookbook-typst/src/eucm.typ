#import "/book.typ": *
#show: book-page.with(title: "Extended UCM (EUCM)")

= Extended UCM (EUCM)

Khomutenko et al. (2016). UCM with one extra parameter $beta$ that reshapes the projection surface: the cross-section of the virtual sphere can become an ellipse when $beta != 1$, which makes EUCM more accurate on fisheye lenses with strong tangential distortion.

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$f_x$], [Focal length, $x$], [pixels], [$f_x > 0$, finite],
  [$f_y$], [Focal length, $y$], [pixels], [$f_y > 0$, finite],
  [$c_x$], [Principal point, $x$], [pixels], [finite],
  [$c_y$], [Principal point, $y$], [pixels], [finite],
  [$alpha$], [Sphere-plane coupling], [—], [$0 <= alpha <= 1$],
  [$beta$], [Ellipticity], [—], [$beta > 0$],
)

Total: #strong[6 parameters], in the order $[f_x , f_y , c_x , c_y , alpha , beta ]$.

== Projection

With $r^2 = x^2 + y^2$, the elliptic distance and the blended denominator are

$ d = sqrt(beta thin (x^2 + y^2 ) + z^2) , wide D = alpha thin d + (1 - alpha ) thin z, $

and the pixel is

$ u & = f_x thin frac(x, D) + c_x , \ v & = f_y thin frac(y, D) + c_y . $

Setting $beta = 1$ recovers UCM exactly.

#strong[Validity.] The denominator must satisfy $D >= epsilon _g$, else `DenominatorTooSmall`. For $alpha > frac(1, 2)$ there is an additional geometric condition $z >= D thin frac(alpha - 1, 2 alpha - 1)$; a point failing it is behind the projection surface and raises `PointBehindCamera`.

== Inverse Projection <eucm--unprojection>

#strong[Algebraic] (Usenko et al., 3DV 2018, Eq. 41). From $m_x = (u - c_x )/f_x$, $m_y = (v - c_y )/f_y$ and $r^2 = m_x ^2 + m_y ^2$,

$ m_z = frac(1 - beta thin alpha ^2 thin r^2, alpha sqrt(1 - (2 alpha - 1) thin beta thin r^2) + (1 - alpha )) , $

and the bearing is $(m_x , m_y , m_z )$ normalised to a unit ray.

#strong[Validity.] For $alpha > frac(1, 2)$ a real solution requires $r^2 <= frac(1, (2 alpha - 1) thin beta)$; violating this (or a negative radicand) raises `PointOutsideImage`, and a vanishing denominator raises `UnprojectionError::DenominatorTooSmall`.

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian <eucm--jacobians>

The elliptic-distance partials are $partial d/ partial x = beta x/d$, $partial d/ partial y = beta y/d$, $partial d/ partial z = z/d$, so $partial D/ partial x_i = alpha thin partial d/ partial x_i + (1- alpha ) thin delta _(i,z)$. The $2 times 3$ point Jacobian is then the quotient rule applied to $u = f_x thin x/D + c_x$ and $v = f_y thin y/D + c_y$.

== Intrinsic Jacobian

With parameter order $[f_x , f_y , c_x , c_y , alpha , beta ]$, the linear columns are the pinhole form, and the two distortion columns use $partial D/ partial alpha = d - z$ and $partial D/ partial beta = alpha thin (x^2 + y^2 )/(2 d)$:

$ frac(partial (u, v), partial alpha) = mat(delim: "[", -f_x thin x thin (d - z)/D^2 ; -f_y thin y thin (d - z)/D^2 ) , wide frac(partial (u, v), partial beta) = mat(delim: "[", -f_x thin x thin alpha thin (x^2 + y^2 )/(2 d thin D^2 ); -f_y thin y thin alpha thin (x^2 + y^2 )/(2 d thin D^2 )) . $

== Linear Estimation

A linear least-squares estimate of $alpha$ is available, with $beta$ reset to $1$ (the UCM limit). It is the UCM system with $d = sqrt(beta thin (x^2 + y^2 ) + z^2)$; per correspondence, with $u_c = u - c_x$, $v_c = v - c_y$,

$ u_c thin (d - z) thin alpha = f_x thin x - u_c thin z, wide v_c thin (d - z) thin alpha = f_y thin y - v_c thin z . $

Stack across all correspondences and solve by SVD. #strong[At least 1 correspondence] is required.

== Example

```rust
use apex_sensor_models::camera::{EucmCamera, PinholeParams, DistortionModel};

let pinhole = PinholeParams::new(300.0, 300.0, 320.0, 240.0)?;
let distortion = DistortionModel::EUCM { alpha: 0.6, beta: 1.0 };
let camera = EucmCamera::new(pinhole, distortion)?;
# Ok::<(), apex_sensor_models::camera::CameraModelError>(())
```

== References

- Khomutenko, B., Garcia, G. & Martinet, P. (2016). #emph[An Enhanced Unified Camera Model]. IEEE Robotics and Automation Letters 1(1), 137–144.
- Usenko, V., Demmel, N. & Cremers, D. (2018). #emph[The Double Sphere Camera Model]. 3DV 2018 (Eq. 41 for the EUCM inverse).
