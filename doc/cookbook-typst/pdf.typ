#import "/templates/ebook.typ"

#show: ebook.project.with(
  title: "Apex Sensor Models Cookbook",
  subtitle: "Camera projections, analytic Jacobians, IMU preintegration, and LiDAR math in apex-sensor-models",
  authors: ("Amin Abouee",),
  spec: "book.typ",
  inc: it => include it,
)
