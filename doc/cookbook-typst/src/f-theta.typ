#import "/book.typ": *
#show: book-page.with(title: "F-Theta (NVIDIA)")

= F-Theta (NVIDIA)

The NVIDIA f-theta fisheye model. A degree-4 polynomial maps the #strong[incidence angle] $theta$ of a 3D ray to an #strong[image-plane radius] $f( theta )$, while the #strong[azimuth] $phi$ of the ray is preserved exactly. The model is isotropic — the polynomial absorbs the focal length, so there is no separate $f_x$ / $f_y$ — and is the convention used by NVIDIA DriveWorks for automotive surround-view cameras. It handles fields of view up to about $220°$.

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$c_x$], [Principal point, $x$], [pixels], [finite],
  [$c_y$], [Principal point, $y$], [pixels], [finite],
  [$k_1$], [Linear coefficient (focal length)], [px/rad], [$k_1 > 0$, finite],
  [$k_2$], [Quadratic coefficient], [px/rad²], [finite],
  [$k_3$], [Cubic coefficient], [px/rad³], [finite],
  [$k_4$], [Quartic coefficient], [px/rad⁴], [finite],
)

Total: #strong[6 parameters], in the order $[c_x , c_y , k_1 , k_2 , k_3 , k_4 ]$.

== Projection

With $d = sqrt(x^2 + y^2 + z^2)$, the incidence angle $theta = arccos (z/d) in [0, pi ]$ and the image-plane radius $r_p = sqrt(x^2 + y^2)$, the forward polynomial is

$ f( theta ) = k_1 theta + k_2 theta ^2 + k_3 theta ^3 + k_4 theta ^4 . $

Spreading $f( theta )$ along the image-plane unit direction $(x/r_p , thin y/r_p )$,

$ u & = c_x + f( theta ) thin frac(x, r_p ) , \ v & = c_y + f( theta ) thin frac(y, r_p ) . $

#strong[Validity.] The depth must satisfy $z >= epsilon _g$ (`MIN_DEPTH`), else `PointBehindCamera`. The on-axis case $r_p < epsilon _g$ has no defined azimuth and projects exactly to the principal point $(u, v) = (c_x , c_y )$.

== Inverse Projection <f-theta--unprojection>

#strong[Iterative.] With $delta _x = u - c_x$, $delta _y = v - c_y$ and $r_d = sqrt(delta _x ^2 + delta _y ^2)$, solve $f( theta ) = r_d$ by Newton-Raphson from $theta _0 = r_d / k_1$, using $f'( theta ) = k_1 + 2 k_2 theta + 3 k_3 theta ^2 + 4 k_4 theta ^3$ (up to 100 iterations). The unit ray is

$ bold(r) = op("normalize") mat(delim: "[", sin theta thin delta _x / r_d ; sin theta thin delta _y / r_d ; cos theta) . $

#strong[Validity.] If $r_d < epsilon _g$ the ray is $(0, 0, 1)$. If Newton-Raphson returns a non-finite or negative $theta$, the inverse raises `UnprojectionError::Diverged`.

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian <f-theta--jacobians>

With $r_p = sqrt(x^2 + y^2)$, $d^2 = x^2 + y^2 + z^2$, and the two scalars

$ A = frac(f'( theta ) thin z, r_p ^2 thin d^2) , wide B = frac(f( theta ), r_p ^3) , $

the $2 times 3$ point Jacobian is

$ frac(partial (u, v), partial (x, y, z)) = mat(delim: "[", A x^2 + B y^2 , (A - B) thin x y, -f'( theta ) thin x / d^2 ; (A - B) thin x y, A y^2 + B x^2 , -f'( theta ) thin y / d^2 ) . $

#strong[At the optical axis] ($r_p < epsilon _g$) this degenerates to $mat(delim: "[", k_1 /z, 0, 0; 0, k_1 /z, 0)$.

== Intrinsic Jacobian

With parameter order $[c_x , c_y , k_1 , k_2 , k_3 , k_4 ]$ and the azimuth cosines $c_ phi = x/r_p$, $s_ phi = y/r_p$,

$ frac(partial (u, v), partial (c_x , c_y , k_1 , k_2 , k_3 , k_4 )) = mat(delim: "[", 1, 0, theta thin c_ phi, theta ^2 c_ phi, theta ^3 c_ phi, theta ^4 c_ phi; 0, 1, theta thin s_ phi, theta ^2 s_ phi, theta ^3 s_ phi, theta ^4 s_ phi) . $

#strong[At the optical axis] the four $k_i$ columns are zero.

== Linear Estimation

For each correspondence compute $theta = arccos (z/d)$ and the observed radius $r = sqrt((u - c_x )^2 + (v - c_y )^2)$. The polynomial is linear in the $k_i$, giving a Vandermonde row

$ mat(delim: "[", theta, theta ^2 , theta ^3 , theta ^4 ) mat(delim: "[", k_1 ; k_2 ; k_3 ; k_4 ) = r . $

Stack across all correspondences and solve by SVD. #strong[At least 4 correspondences] are required. The estimator returns a fresh `FThetaCamera` value (rather than mutating in place, unlike the other models).

== Example

```rust
use apex_sensor_models::camera::FThetaCamera;

let camera = FThetaCamera::new(
    640.0, 400.0,
    apex_sensor_models::camera::DistortionModel::FTheta {
        k1: 800.0, k2: -0.5, k3: 0.1, k4: -0.01,
    },
)?;
# Ok::<(), apex_sensor_models::camera::CameraModelError>(())
```

== References

- NVIDIA, #emph[The f-theta Camera Model], DriveWorks technical documentation.
- Scaramuzza, D., Martinelli, A. & Siegwart, R. (2006). #emph[A Flexible Technique for Accurate Omnidirectional Camera Calibration and Structure from Motion]. ICVS 2006.
- Abraham, S. & Förstner, W. (2005). #emph[Fish-Eye-Stereo Calibration and Epipolar Rectification]. ISPRS Journal of Photogrammetry and Remote Sensing 59(5), 278–288.
