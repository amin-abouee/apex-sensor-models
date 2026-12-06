# Fisheye62 (Project Aria)

[Fisheye624](./fisheye624.md) without the thin-prism terms: a fisheye
polynomial in the incidence angle $\theta$ with **six radial** terms and
**two tangential** terms. Aria's name for it reads off the parameters.

## Parameters

| Symbol | Name | Units | Range |
|---|---|---|---|
| $f_x, f_y$ | Focal lengths | pixels | $> 0$, finite |
| $c_x, c_y$ | Principal point | pixels | finite |
| $k_0 \dots k_5$ | Radial coefficients | — | finite |
| $p_0, p_1$ | Tangential coefficients | — | finite |

Total: **12 parameters**, in the order
$[f_x, f_y, c_x, c_y, k_0 \dots k_5, p_0, p_1]$. Project Aria's own vector has
one focal length and 11 entries, $[f, c_x, c_y, k_0 \dots k_5, p_0, p_1]$:
`Fisheye62Camera::from_aria_params` and `to_aria_params`.

## Projection

With $\rho = \sqrt{x^2 + y^2}$ and $\theta = \operatorname{atan2}(\rho, z)$:

$$
R(\theta) = \theta + k_0 \theta^3 + k_1 \theta^5 + k_2 \theta^7 + k_3 \theta^9 + k_4 \theta^{11} + k_5 \theta^{13},
\qquad
\begin{bmatrix} x_r \\ y_r \end{bmatrix} = \frac{R(\theta)}{\rho} \begin{bmatrix} x \\ y \end{bmatrix} .
$$

With $r_d^2 = x_r^2 + y_r^2$, the tangential correction is

$$
\mathbf{t} = \begin{bmatrix} p_0 (2 x_r^2 + r_d^2) + 2 p_1 x_r y_r \\ p_1 (2 y_r^2 + r_d^2) + 2 p_0 x_r y_r \end{bmatrix},
$$

and the pixel is

$$
\begin{aligned}
u &= f_x (x_r + t_x) + c_x, \\
v &= f_y (y_r + t_y) + c_y .
\end{aligned}
$$

**Validity.** $z \ge \epsilon_g$, else `PointBehindCamera`. On the axis
($\rho < \epsilon_g$) $R(\theta)/\rho \to 1/z$, so the point lands on the
principal point.

## Inverse Projection

Two Newton iterations, as in the reference implementation.

1. **Undo the tangential correction.** With $\mathbf{m} = ((u - c_x)/f_x,\ (v - c_y)/f_y)$,
   solve $\boldsymbol{\xi} + \mathbf{t}(\boldsymbol{\xi}) = \mathbf{m}$ for
   $\boldsymbol{\xi} = (x_r, y_r)$, started at $\mathbf{m}$, with the $2 \times 2$
   Jacobian $\partial\mathbf{t}/\partial\boldsymbol{\xi}$ below.
2. **Undo the radial polynomial.** Solve $R(\theta) = \lVert\boldsymbol{\xi}\rVert$ by
   Newton on $R'(\theta) = 1 + \sum_i (2i + 3) k_i \theta^{2i + 2}$, started at
   $\lVert\boldsymbol{\xi}\rVert$. If Newton does not converge, bisection on
   $[0, \pi/2)$ is tried before giving up.

The unit ray is $(\sin\theta\, \boldsymbol{\xi}/\lVert\boldsymbol{\xi}\rVert,\ \cos\theta)$,
and $\lVert\boldsymbol{\xi}\rVert < \epsilon_g$ gives exactly $(0, 0, 1)$.

A pixel whose angle would reach $\pi/2$ is **rejected** with
`UnprojectionError::RadiusOutOfDomain`, never clamped: the model ends there, and `project` needs
$z \ge \epsilon_g$.

**Jacobian.** With $J_\pi$ the point Jacobian (see *Point Jacobian*) evaluated
at the unit ray $\mathbf{p} = \mathbf{r}$, and $B$ an orthonormal basis of the
tangent plane $\mathbf{r}^{\perp}$,

$$
\frac{\partial \mathbf{r}}{\partial (u, v)} = B\,(J_\pi B)^{-1},
\qquad
B = [\mathbf{b}_1\ \mathbf{b}_2],\quad
\mathbf{b}_1 = \frac{\mathbf{r} \times \mathbf{e}_z}{\lVert \mathbf{r} \times \mathbf{e}_z \rVert},\quad
\mathbf{b}_2 = \mathbf{r} \times \mathbf{b}_1,
$$

with $\mathbf{b}_1 = \mathbf{e}_x$ on the optical axis. It is the $3 \times 2$
derivative of `unproject`, orthogonal to $\mathbf{r}$ because the ray is a unit
vector.

## Point Jacobian

With $g = R(\theta)/\rho$ and $\boldsymbol{\xi} = g\,(x, y)$,

$$
\frac{\partial \boldsymbol{\xi}}{\partial \mathbf{p}}
= g \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}
+ \begin{bmatrix} x \\ y \end{bmatrix} \nabla g^{\top},
\qquad
\nabla g = \frac{R'(\theta)}{\rho} \nabla\theta - \frac{R(\theta)}{\rho^2} \nabla\rho ,
$$

with $\nabla\theta = \big(\tfrac{zx}{\rho(\rho^2+z^2)},\ \tfrac{zy}{\rho(\rho^2+z^2)},\ -\tfrac{\rho}{\rho^2+z^2}\big)$
and $\nabla\rho = (x/\rho,\ y/\rho,\ 0)$. The pixel Jacobian is
$\operatorname{diag}(f_x, f_y)\,(I + \partial\mathbf{t}/\partial\boldsymbol{\xi})\,\partial\boldsymbol{\xi}/\partial\mathbf{p}$,
where

$$
\frac{\partial\mathbf{t}}{\partial\boldsymbol{\xi}} =
\begin{bmatrix}
6 p_0 x_r + 2 p_1 y_r & 2 p_0 y_r + 2 p_1 x_r \\
2 p_1 x_r + 2 p_0 y_r & 6 p_1 y_r + 2 p_0 x_r
\end{bmatrix}.
$$

On the axis the limit $\partial\boldsymbol{\xi}/\partial\mathbf{p} = [\,1/z,\ 0,\ -x/z^2;\ 0,\ 1/z,\ -y/z^2\,]$ is used.

## Intrinsic Jacobian

Columns follow the parameter order. With $\mathbf{d} = \boldsymbol{\xi} + \mathbf{t}$:

| Column | $\partial(u, v)$ |
|---|---|
| $f_x,\ f_y$ | $(d_x, 0),\ (0, d_y)$ |
| $c_x,\ c_y$ | $(1, 0),\ (0, 1)$ |
| $k_i$ | $\operatorname{diag}(f_x, f_y)\,(I + \partial\mathbf{t}/\partial\boldsymbol{\xi})\ \theta^{2i+3}\,(x, y)/\rho$ |
| $p_0$ | $\big(f_x (2 x_r^2 + r_d^2),\ f_y\, 2 x_r y_r\big)$ |
| $p_1$ | $\big(f_x\, 2 x_r y_r,\ f_y (2 y_r^2 + r_d^2)\big)$ |

## Linear Estimation

Not provided. `Fisheye62Camera` has no `linear_estimation`; use
[Conversion](./conversion.md), which fits the model with Levenberg-Marquardt
over the analytic `jacobian_intrinsics` above.

With the radial coefficients and focal lengths fixed, the pixel is linear in
$(p_0, p_1)$ and $(c_x, c_y)$; with the distortion fixed it is linear in
$(f_x, f_y, c_x, c_y)$. The crate does not expose that alternating step.

## Example

```rust
use apex_sensor_models::camera::{CameraModel, Fisheye62Camera};
use nalgebra::Vector3;

// 12-entry layout: fx fy cx cy k0..k5 p0 p1.
let camera = Fisheye62Camera::try_from(&params[..])?;
let pixel = camera.project(&Vector3::new(0.3, -0.2, 1.0))?;
let ray = camera.unproject(&pixel)?;            // back to the unit ray
let j = camera.jacobian_intrinsics(&Vector3::new(0.3, -0.2, 1.0));  // 2 x 12
```

## References

- [Camera intrinsic models](https://facebookresearch.github.io/projectaria_tools/docs/tech_insights/camera_intrinsic_models), Project Aria documentation.
- `core/calibration/camera_projections/FisheyeRadTanThinPrism.h`
  (`Fisheye62 = FisheyeRadTanThinPrism<6, true, false, true>`), in
  [facebookresearch/projectaria_tools](https://github.com/facebookresearch/projectaria_tools).
- Kannala, J. & Brandt, S. S. (2006). *A Generic Camera Model and Calibration Method for Conventional, Wide-Angle, and Fish-Eye Lenses*. IEEE TPAMI 28(8), 1335–1340.

This crate is an independent implementation with analytic Jacobians. Its tests
compare projection against values computed from the reference's formulas, the
Jacobians against central differences, and the whole model against
Kannala-Brandt where the two coincide.
