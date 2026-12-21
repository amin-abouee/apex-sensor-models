#import "/book.typ": *
#show: book-page.with(title: "Double Sphere")

= Double Sphere

Usenko et al. (2018). A point is first projected onto a unit sphere displaced by $xi$ along the optical axis, then onto a second unit sphere. The resulting projection is closed-form and empirically outperforms UCM and EUCM on cameras with FOV $> 180°$ (catadioptric panoramic rigs, $360°$ lenses).

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$f_x$], [Focal length, $x$], [pixels], [$f_x > 0$, finite],
  [$f_y$], [Focal length, $y$], [pixels], [$f_y > 0$, finite],
  [$c_x$], [Principal point, $x$], [pixels], [finite],
  [$c_y$], [Principal point, $y$], [pixels], [finite],
  [$xi$], [First-sphere offset], [—], [$-1 <= xi <= 1$],
  [$alpha$], [Second-sphere coupling], [—], [$0 < alpha <= 1$],
)

Total: #strong[6 parameters], in the order $[f_x , f_y , c_x , c_y , xi , alpha ]$.

== Projection

With $r^2 = x^2 + y^2$, the two sphere distances and the blended denominator are

$ d_1 = sqrt(x^2 + y^2 + z^2) , wide w = xi thin d_1 + z, wide d_2 = sqrt(x^2 + y^2 + w^2) , $

$ D = alpha thin d_2 + (1 - alpha ) thin w, $

and the pixel is

$ u & = f_x thin frac(x, D) + c_x , \ v & = f_y thin frac(y, D) + c_y . $

#strong[Validity.] Define $w_1 = (1- alpha )/ alpha$ if $alpha > frac(1, 2)$, else $w_1 = alpha /(1- alpha )$, and $w_2 = frac(w_1 + xi, sqrt(2 w_1 xi + xi ^2 + 1))$. The forward map requires the geometric condition $z > -w_2 thin d_1$; failing it raises `ProjectionError::OutOfDomain`. The denominator must also satisfy $D >= epsilon _g$, else `DenominatorTooSmall`.

== Inverse Projection <double-sphere--unprojection>

#strong[Algebraic.] From $m_x = (u - c_x )/f_x$, $m_y = (v - c_y )/f_y$ and $r^2 = m_x ^2 + m_y ^2$, undo the second sphere,

$ m_z = frac(1 - alpha ^2 thin r^2, alpha sqrt(1 - (2 alpha - 1) thin r^2) + (1 - alpha )) , $

then undo the first with the lifting coefficient

$ kappa = frac(m_z thin xi + sqrt(m_z ^2 + (1 - xi ^2 ) thin r^2), m_z ^2 + r^2) , $

giving the point $( kappa m_x , med kappa m_y , med kappa m_z - xi )$, normalised to a unit ray.

#strong[Validity.] For $alpha > frac(1, 2)$ a real solution requires $r^2 <= frac(1, 2 alpha - 1)$; otherwise (or when $m_z ^2 + r^2 < epsilon _g$) the point is `PointOutsideImage`.

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian <double-sphere--jacobians>

The chain rule runs through $d_1$, $w = xi d_1 + z$, $d_2$, and $D = alpha d_2 + (1- alpha ) w$:

$ frac(partial d_1, partial x_i) = frac(x_i, d_1) , wide frac(partial w, partial x_i) = xi thin frac(x_i, d_1) (i in brace.l x, y brace.r ), wide frac(partial w, partial z) = xi thin frac(z, d_1) + 1, $

$ frac(partial d_2, partial x_i) = frac(x_i + w thin partial w/ partial x_i, d_2) , wide frac(partial D, partial x_i) = alpha thin frac(partial d_2, partial x_i) + (1 - alpha ) thin frac(partial w, partial x_i) . $

The $2 times 3$ point Jacobian is then the quotient rule on $u = f_x x/D + c_x$ and $v = f_y y/D + c_y$.

== Intrinsic Jacobian

With parameter order $[f_x , f_y , c_x , c_y , xi , alpha ]$, the linear columns are the pinhole form. The $xi$ column propagates $partial w/ partial xi = d_1$ through $d_2$ and $D$. The $alpha$ column uses $partial D/ partial alpha = d_2 - w$:

$ frac(partial (u, v), partial alpha) = mat(delim: "[", -f_x thin x thin (d_2 - w)/D^2 ; -f_y thin y thin (d_2 - w)/D^2 ) . $

== Linear Estimation

A linear least-squares estimate of $alpha$ is available, with $xi$ fixed to $0$ (the UCM limit). It is the UCM system with $d = sqrt(x^2 + y^2 + z^2)$; per correspondence, with $u_c = u - c_x$, $v_c = v - c_y$,

$ u_c thin (d - z) thin alpha = f_x thin x - u_c thin z, wide v_c thin (d - z) thin alpha = f_y thin y - v_c thin z . $

Stack across all correspondences and solve by SVD. #strong[At least 1 correspondence] is required.

== Example

```rust
use apex_sensor_models::camera::{DoubleSphereCamera, PinholeParams, DistortionModel};

let pinhole = PinholeParams::new(300.0, 300.0, 320.0, 240.0)?;
let distortion = DistortionModel::DoubleSphere { xi: -0.2, alpha: 0.6 };
let camera = DoubleSphereCamera::new(pinhole, distortion)?;
# Ok::<(), apex_sensor_models::camera::CameraModelError>(())
```

== References

- Usenko, V., Demmel, N., Schubert, D., Stückler, J. & Cremers, D. (2018). #emph[The Double Sphere Camera Model]. 3DV 2018, 552–560. arXiv:1807.08957.
