#import "/book.typ": *
#show: book-page.with(title: "Pinhole")

= Pinhole

The simplest perspective camera. There is no lens distortion: a 3D point $p_(upright("cam")) = (x, y, z)$ in the camera frame is mapped to a pixel $p_("uv") = (u, v)$ by a single division by the depth $z$, followed by the focal lengths $f_x , f_y$ and the principal point $(c_x , c_y )$.

It is the right baseline for narrow field-of-view lenses ($"FOV" < 90°$) and the natural initial estimate when calibrating any of the richer models in this book.

== Parameters

#table(
  columns: (auto, auto, auto, auto),
  table.header([Symbol], [Name], [Units], [Range]),
  [$f_x$], [Focal length, $x$], [pixels], [$f_x > 0$, finite],
  [$f_y$], [Focal length, $y$], [pixels], [$f_y > 0$, finite],
  [$c_x$], [Principal point, $x$], [pixels], [finite],
  [$c_y$], [Principal point, $y$], [pixels], [finite],
)

Total: #strong[4 parameters], in the order $[f_x , f_y , c_x , c_y ]$. No distortion vector.

== Projection

Writing the normalised (retinal) coordinates as $x' = x/z$ and $y' = y/z$, the pinhole map applies the focal length and principal point directly:

$ u & = f_x thin frac(x, z) + c_x , \ v & = f_y thin frac(y, z) + c_y . $

Equivalently, with the calibration matrix $K = mat(delim: "[", f_x , 0, c_x ; 0, f_y , c_y ; 0, 0, 1)$, the projection in homogeneous form is $mat(delim: "[", u; v; 1) tilde.op K mat(delim: "[", x; y; z)$.

#strong[Validity.] The point must lie in front of the camera: the map requires $z >= epsilon _g$ ($epsilon _g = 10^(-6)$). A depth $z < epsilon _g$ is rejected with `PointBehindCamera { z, min_z: `$epsilon _g$` }`.

== Inverse Projection <pinhole--unprojection>

Algebraic and defined everywhere in the image plane. From the normalised coordinates $m_x = (u - c_x )/f_x$ and $m_y = (v - c_y )/f_y$, the back-projected unit ray is

$ bold(r) = frac(1, sqrt(m_x ^2 + m_y ^2 + 1)) mat(delim: "[", m_x ; m_y ; 1) . $

#strong[Validity.] None — there is no iteration and no bounded domain, so the inverse never fails (its `Result` exists only for trait uniformity).

#strong[Jacobian.] With $J_ pi$ the point Jacobian (see #emph[Point Jacobian]) evaluated at the unit ray $bold(p) = bold(r)$, and $B$ an orthonormal basis of the tangent plane $bold(r) ^(perp)$,

$ frac(partial bold(r), partial (u, v)) = B thin (J_ pi B)^(-1) , wide B = [ bold(b) _1 bold(b) _2 ], quad bold(b) _1 = frac(bold(r) times bold(e) _z, norm(bold(r) times bold(e) _z )) , quad bold(b) _2 = bold(r) times bold(b) _1 , $

with $bold(b) _1 = bold(e) _x$ on the optical axis. It is the $3 times 2$ derivative of `unproject`, orthogonal to $bold(r)$ because the ray is a unit vector.

== Point Jacobian <pinhole--jacobians>

Differentiating $(u, v)$ with respect to $(x, y, z)$ gives the $2 times 3$ matrix

$ frac(partial (u, v), partial (x, y, z)) = mat(delim: "[", f_x / z, 0, -f_x thin x / z^2 ; 0, f_y / z, -f_y thin y / z^2 ) . $

== Intrinsic Jacobian

With parameter order $[f_x , f_y , c_x , c_y ]$ and $x' = x/z$, $y' = y/z$,

$ frac(partial (u, v), partial (f_x , f_y , c_x , c_y )) = mat(delim: "[", x', 0, 1, 0; 0, y', 0, 1) . $

== Linear Estimation

Not provided — the pinhole model has no distortion parameters to estimate. Once a planar or checkerboard calibration tool produces $f_x , f_y , c_x , c_y$, the camera is fully specified.

== Example

```rust
use apex_sensor_models::camera::{PinholeCamera, PinholeParams, DistortionModel};

let pinhole = PinholeParams::new(500.0, 500.0, 320.0, 240.0)?;
let camera = PinholeCamera::new(pinhole, DistortionModel::None)?;
# Ok::<(), apex_sensor_models::camera::CameraModelError>(())
```

== References

- Hartley, R. & Zisserman, A. (2003). #emph[Multiple View Geometry in Computer Vision] (2nd ed.). Cambridge University Press.
- Scaramuzza, D. & Fraundorfer, F. (2011). #emph[Visual Odometry: Part I — The First 30 Years and Fundamentals]. IEEE Robotics & Automation Magazine.
