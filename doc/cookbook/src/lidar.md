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

`Moments` is the one accumulator of the LiDAR math: $N$, $\sum p$ and $\sum p\,p^\top$. Moments merge,
and they move with a rigid or affine transform without revisiting the points, so a re-optimized pose
moves a frame's moments and a sweep never re-sums its points. They yield the mean, the scatter

$$
A = \frac{1}{N}\sum_i (p_i - q)(p_i - q)^\top, \qquad q = \frac{1}{N}\sum_i p_i
$$

its eigenvalues, and the best-fit plane.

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

The functions are `fit_plane` (with per-point covariances), `fit_plane_pca` and `fit_plane_irls`
(robust, iteratively reweighted). When the two smallest eigenvalues are closer than $10^{-12}$ the normal
is undefined (a line or a blob, not a plane) and the fit returns an error rather than a normal.
`fit_enclosing_rectangle_2d` searches a range of orientations for the minimum-area rectangle that
encloses the in-plane points.

## Edge features

`extract_lidar_edges` finds foreground depth discontinuities and intensity edges. Within each ring (or an
elevation-quantised pseudo-ring when ring indices are omitted), returns are sorted by azimuth and compared
with their immediate neighbours. Only the **foreground** (smaller-range) return at a depth jump is kept,
so occluded background points do not bleed across silhouette edges.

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

`align_kabsch` solves the least-squares rigid (and optionally similarity) alignment of two corresponded
point sets in closed form (Umeyama, PAMI 1991). The best-fit rotation comes from the SVD of the cross
covariance with the $\det(VU^\top)$ correction, which guarantees $\det R = +1$, a proper rotation and
never a reflection, even for near-coplanar sets. Non-finite input is rejected with an error.
`nearest_neighbors` returns, for each query point, the index of its nearest reference point and the distance to it.

## References

- C. Yuan et al., "Efficient and Probabilistic Adaptive Voxel Mapping for Accurate Online LiDAR
  Odometry" (VoxelMap), RA-L 2022.
- S. Umeyama, "Least-Squares Estimation of Transformation Parameters Between Two Point Patterns", PAMI
  1991.
