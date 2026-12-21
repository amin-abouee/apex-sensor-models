#import "/book.typ": *
#show: book-page.with(title: "Unified Camera Model (UCM)")

= Unified Camera Model (UCM)

Geyer & Daniilidis (2000); Mei & Rives (2007). A point is first projected onto a unit sphere and then onto the perspective image plane, parameterised by a single $alpha in [0, 1]$ that trades off para-perspective ($alpha = 0$) against perspective ($alpha = 1$). Catadioptric and fisheye lenses with FOV between $90°$ and $180°$ are well served by UCM.

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$f_x$], [Focal length, $x$], [pixels], [$f_x > 0$, finite],
  [$f_y$], [Focal length, $y$], [pixels], [$f_y > 0$, finite],
  [$c_x$], [Principal point, $x$], [pixels], [finite],
  [$c_y$], [Principal point, $y$], [pixels], [finite],
  [$alpha$], [Sphere-plane coupling], [—], [$0 <= alpha <= 1$],
)

Total: #strong[5 parameters], in the order $[f_x , f_y , c_x , c_y , alpha ]$.

== Projection

With the ray length $d = sqrt(x^2 + y^2 + z^2)$, the denominator blends the sphere radius and the depth,

$ D = alpha thin d + (1 - alpha ) thin z, $

and the pixel is

$ u & = f_x thin frac(x, D) + c_x , \ v & = f_y thin frac(y, D) + c_y . $

#strong[Validity.] Define the sphere half-angle bound $w = alpha /(1- alpha )$ if $alpha <= frac(1, 2)$, else $w = (1- alpha )/ alpha$. The point must satisfy the geometric condition $z > -w thin d$ (a point inside the virtual sphere is behind the mirror), which raises `PointBehindCamera` on failure. Independently, the denominator must satisfy $D >= epsilon _g$, else `DenominatorTooSmall`.

== Inverse Projection <ucm--unprojection>

#strong[Algebraic] (Mei $xi$-sphere inverse). Let $gamma = 1 - alpha$ and the derived offset $xi = alpha / gamma$. Scale the normalised coordinates by $gamma$,

$ m_x = gamma thin frac(u - c_x, f_x) , wide m_y = gamma thin frac(v - c_y, f_y) , wide r^2 = m_x ^2 + m_y ^2 , $

and form the lifting coefficient

$ kappa = frac(xi + sqrt(1 + (1 - xi ^2 ) thin r^2), 1 + r^2) . $

The bearing is $( kappa m_x , med kappa m_y , med kappa - xi )$, normalised to a unit ray.

#strong[Validity.] For $alpha > frac(1, 2)$ a real solution exists only on the disc $r^2 <= frac(gamma ^2, 2 alpha - 1)$; outside it the point is `PointOutsideImage`. For $alpha <= frac(1, 2)$ the inverse is unconstrained.

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian <ucm--jacobians>

The denominator partials are

$ frac(partial d, partial x_i) = frac(x_i, d) , wide frac(partial D, partial x_i) = alpha frac(x_i, d) + (1 - alpha ) thin delta _(i,z) , $

and the $2 times 3$ point Jacobian is the quotient rule applied to $u = f_x thin x/D + c_x$ and $v = f_y thin y/D + c_y$, e.g. $partial u/ partial x_i = f_x thin (D thin delta _(i,x) - x thin partial D/ partial x_i )/D^2$.

== Intrinsic Jacobian

With parameter order $[f_x , f_y , c_x , c_y , alpha ]$, the linear columns are the pinhole form (with respect to $x/D$), and the $alpha$ column uses $partial D/ partial alpha = d - z$:

$ frac(partial (u, v), partial alpha) = mat(delim: "[", -f_x thin x thin (d - z)/D^2 ; -f_y thin y thin (d - z)/D^2 ) . $

== Linear Estimation

A linear least-squares estimate of $alpha$ is available (the intrinsics $f_x , f_y , c_x , c_y$ must already be set). With $d = sqrt(x^2 + y^2 + z^2)$, $u_c = u - c_x$, $v_c = v - c_y$, each correspondence contributes two scalar equations linear in $alpha$,

$ u_c thin (d - z) thin alpha = f_x thin x - u_c thin z, wide v_c thin (d - z) thin alpha = f_y thin y - v_c thin z . $

Stack across all correspondences and solve by SVD. #strong[At least 1 correspondence] is required.

== Example

```rust
use apex_sensor_models::camera::{UcmCamera, PinholeParams, DistortionModel};

let pinhole = PinholeParams::new(300.0, 300.0, 320.0, 240.0)?;
let distortion = DistortionModel::UCM { alpha: 0.6 };
let camera = UcmCamera::new(pinhole, distortion)?;
# Ok::<(), apex_sensor_models::camera::CameraModelError>(())
```

== References

- Geyer, C. & Daniilidis, K. (2000). #emph[A Unifying Theory for Central Panoramic Systems and Practical Implications]. ECCV 2000, LNCS 1843, 445–461.
- Mei, C. & Rives, P. (2007). #emph[Single View Point Omnidirectional Camera Calibration from Planar Grids]. ICRA 2007, 3945–3950.
