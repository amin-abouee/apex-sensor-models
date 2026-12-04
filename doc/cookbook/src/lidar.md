# LiDAR: Point-Cloud Math

Pure sensor-side LiDAR math with no dependency on the optimizer: per-point noise, point moments, plane
fitting with uncertainty, edge features, sparse voxel maps and closed-form alignment.

## Per-point noise

A return is $p = r\,b$ with range $r$ and unit bearing $b$. Range noise acts along the ray and bearing
noise across it:

$$
\Sigma_p = \sigma_r^2\, b b^\top + r^2 \sigma_\theta^2 \,(I - b b^\top)
$$

so near points are range-limited and far points bearing-limited, which is why a far point on a plane is
less certain than a near one (VoxelMap, Yuan et al., RA-L 2022). `point_covariance` returns `None` for a
point at the sensor origin (no defined bearing below $10^{-6}\,\mathrm{m}$), non-finite input or negative
noise.

## Moments

`Moments` is the one accumulator of the LiDAR math: $N$, $S_1 = \sum p$ (`sum`), and
$S_2 = \sum p\,p^\top$ (`outer`). Moments merge by summing all three fields, and they move with a rigid
pose (`transformed`) or general affine map $p \mapsto A p + b$ (`transformed_affine`) without revisiting the
points:

$$
N' = N, \qquad
S_1' = A S_1 + N b, \qquad
S_2' = A S_2 A^\top + (A S_1) b^\top + b (A S_1)^\top + N b b^\top.
$$

Thus a re-optimized pose moves a frame's moments and a sweep never re-sums its points. They yield the mean,
the scatter

$$
A = \frac{1}{N}\sum_i (p_i - q)(p_i - q)^\top, \qquad q = \frac{1}{N}\sum_i p_i
$$

its eigenvalues, and the best-fit plane (`Moments::plane`, requiring $N \ge 3$ and eigenvalue gap
$\lambda_1 - \lambda_0 \ge 10^{-14}$).

## Plane fitting with uncertainty

The plane is $(n, q)$: unit normal $n$, the eigenvector of the smallest eigenvalue of $A$, and centroid
$q$, so that $n^\top x + d = 0$ with $d = -n^\top q$. With $A = \sum_k \lambda_k u_k u_k^\top$ and
$\lambda_0 \le \lambda_1 \le \lambda_2$, first-order eigenvector perturbation gives, per point,

$$
\frac{\partial n}{\partial p_i} = \sum_{m=1,2} u_m \,
\frac{\big((p_i - q)\cdot u_0\big)\, u_m^\top + \big((p_i - q)\cdot u_m\big)\, u_0^\top}{N(\lambda_0 - \lambda_m)},
\qquad \frac{\partial q}{\partial p_i} = \frac{I}{N}
$$

and the plane covariance follows by propagating each point's own covariance

$$
\Sigma_{(n,q)} = \sum_i J_i \Sigma_i J_i^\top, \qquad J_i = \begin{bmatrix}\partial n/\partial p_i \\ \partial q/\partial p_i\end{bmatrix} \in \mathbb{R}^{6\times 3}
$$

The functions are `fit_plane` (with per-point covariances, returning `PlaneResult`), `fit_plane_pca`, and
`fit_plane_irls` (runs PCA up to three trimming rounds, keeping points within $|n^\top p + d| \le \text{inlier\_m}$
until the active set stabilizes or drops below 3 points). When the two smallest eigenvalues are closer than
$10^{-12}$ the normal is undefined (a line or a blob, not a plane) and the fit fails (`PlaneError::Degenerate`
in `fit_plane`). `fit_enclosing_rectangle_2d` searches a range of orientations for the minimum-area rectangle
that encloses the in-plane points.

## Edge features

`extract_lidar_edges` takes `LidarRingReturn` samples and `LidarEdgeOptions`, discarding returns outside
`[min_range_m, max_range_m]`. Within each `ring` (or elevation-quantized $0.5^\circ$ pseudo-ring when `ring`
is `None`), returns are sorted by azimuth $\operatorname{atan2}(y, x)$ and compared against their immediate
left/right neighbors:

- **Depth edge:** flagged when a neighbor is farther by $\text{other\_range} - \text{cur\_range} > \max(\text{depth\_jump\_abs\_m},\ \text{depth\_jump\_rel}\cdot\text{cur\_range})$, keeping only the **foreground** (smaller-range) point so occluded background points do not bleed across silhouette edges.
- **Intensity edge:** when `intensity_jump` is set and the neighbor's range differs by at most the depth threshold, flagged when $|I_{\text{cur}} - I_{\text{other}}| > \text{intensity\_jump}$.

Each extracted `LidarEdgePoint` carries a normalized strength weight clamped to $[0.25, 1.0]$.

## Voxel maps

A sensor-agnostic sparse voxel layer: it ingests 3-D points from any source and stores them in a sparse
grid, so registration, queries and downsampling see a bounded, indexed representation instead of an
ever-growing cloud. Two backends share one surface (`insert`, `get`, `update_or_insert`,
`query_box_pairs`, iteration):

- `VoxelHash`: a flat `HashMap<[i32; 3], V>`, simplest and fastest for small-to-medium maps.
- `VoxelMap`: a chunked two-level structure (the Bonxai/OpenVDB design), voxels in $16^3$ chunks, memory
  proportional to occupied voxels and contiguous binary-search reads.

On top of them sit plane-bearing maps (`VoxelPlaneMap`, `WindowVoxelMap`, `PlaneBundle`) and
`downsample_points`.

**Determinism.** Iteration order of both backends is unspecified. Everything order-sensitive the module
exposes (`downsample_points`, `integrate_points`) produces key-sorted, run-to-run deterministic output.
The parallel integrator is deterministic in content, but the last ulp of accumulated centroids depends
on the rayon schedule; the sequential path is bitwise-stable.

## Closed-form registration

`align_kabsch(src, dst, estimate_scale)` solves the least-squares rigid (or similarity) alignment minimizing
$\sum_i \|s R\,\text{src}_i + t - \text{dst}_i\|^2$ (Umeyama, PAMI 1991):

1. Validate $N \ge 3$ (`LidarError::TooFewPoints`) and matching lengths (`LidarError::SizeMismatch`), then
   compute centroids $\bar{s}, \bar{d}$ and centered cross-covariance $C = \sum_i (\text{src}_i - \bar{s})(\text{dst}_i - \bar{d})^\top$.
2. Factor $C = U \Sigma V^\top$ (`LidarError::SvdFailed` / `LidarError::NonFinite`), verify rank $\ge 2$
   (`LidarError::Degenerate`), and set $R = V\,\mathrm{diag}(1, 1, \det(VU^\top))\,U^\top$ so $\det R = +1$
   (a proper rotation, never a reflection).
3. If `estimate_scale` is true, set $s = \mathrm{tr}(R C) / \sum_i \|\text{src}_i - \bar{s}\|^2$; otherwise $s = 1$.
4. Recover the translation $t = \bar{d} - s R\,\bar{s}$.

`nearest_neighbors` returns, for each query point, the index of its nearest reference point and the distance to it.

## References

- C. Yuan et al., "Efficient and Probabilistic Adaptive Voxel Mapping for Accurate Online LiDAR
  Odometry" (VoxelMap), RA-L 2022.
- S. Umeyama, "Least-Squares Estimation of Transformation Parameters Between Two Point Patterns", PAMI
  1991.
