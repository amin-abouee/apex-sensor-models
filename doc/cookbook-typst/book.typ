#import "@preview/shiroa:0.4.0": *

#show: book

#book-meta(
  title: "Apex Sensor Models Cookbook",
  description: "Mathematical reference for the camera, IMU and LiDAR models in apex-sensor-models.",
  repository: "https://github.com/amin-abouee/apex-sensor-models",
  repository-edit: "https://github.com/amin-abouee/apex-sensor-models/edit/main/doc/cookbook-typst/{path}",
  authors: ("Amin Abouee",),
  language: "en",
  summary: [
    #prefix-chapter("src/introduction.typ")[Introduction]

    = Camera Models
    - #chapter("src/pinhole.typ")[Pinhole]
    - #chapter("src/rad-tan.typ")[Radial-Tangential (Brown-Conrady)]
    - #chapter("src/kannala-brandt.typ")[Kannala-Brandt Fisheye]
    - #chapter("src/fisheye62.typ")[Fisheye62 (Project Aria)]
    - #chapter("src/fisheye624.typ")[Fisheye624 (Project Aria)]
    - #chapter("src/fov.typ")[Field-of-View (FOV)]
    - #chapter("src/ucm.typ")[Unified Camera Model (UCM)]
    - #chapter("src/eucm.typ")[Extended UCM (EUCM)]
    - #chapter("src/double-sphere.typ")[Double Sphere]
    - #chapter("src/f-theta.typ")[F-Theta (NVIDIA)]
    - #chapter("src/bal-pinhole.typ")[BAL Pinhole]

    = Converting Between Models
    - #chapter("src/conversion.typ")[Conversion]

    = IMU
    - #chapter("src/imu.typ")[Preintegration and Rectification]

    = LiDAR
    - #chapter("src/lidar.typ")[Point-Cloud Math]

    = Appendix
    - #chapter("src/references.typ")[References]
  ],
)

#build-meta(dest-dir: "book")

// Re-export page template and Apex cookbook helpers
#import "/templates/page.typ": (
  project,
  heading-reference,
  apx-note,
  apx-example,
  apx-paper,
  apx-warning,
  apx-derive,
  apx-check,
  apx-table,
  apx-symbols,
  apx-figure,
  SE, SO, Sim, SGal, Exp, Log, Ad, diag, tr, atan2, argmin, argmax, sign, vecop, norm,
)
#let book-page = project
#let cross-link = cross-link
#let heading-reference = heading-reference
