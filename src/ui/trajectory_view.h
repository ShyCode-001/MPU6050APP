#pragma once
// Right-hand 3D trajectory view. Points are appended from NavWorker batches at
// the frame rate (the 40-60 Hz repaint is only a display refresh, not the
// trajectory rate). Equal axis scaling; free orbit rotation + wheel zoom in 3D
// mode; XY/XZ/YZ plane modes; unit toggle m/cm; invalid intervals are drawn as
// broken gray segments, never as valid positioning.
// Plain QWidget with QPainter software rendering: a QOpenGLWidget crashed
// reproducibly under xcb/XWayland (GL context race) on the target workstation,
// and nothing here needs hardware GL.
#include <QPoint>
#include <QWidget>
#include <vector>

#include "navigation/nav_worker.h"

class TrajectoryView : public QWidget {
  Q_OBJECT
 public:
  enum class Plane { View3D, XY, XZ, YZ };

  explicit TrajectoryView(QWidget* parent = nullptr);
  void appendPoints(const std::vector<TrajPoint>& pts);
  void clearPath();
  void setPlane(Plane p);
  void setUseCm(bool cm);

 protected:
  void paintEvent(QPaintEvent*) override;
  void mousePressEvent(QMouseEvent* e) override;
  void mouseMoveEvent(QMouseEvent* e) override;
  void mouseReleaseEvent(QMouseEvent* e) override;
  void wheelEvent(QWheelEvent* e) override;

 private:
  struct Projection {
    double scale = 1;                // px per meter
    double cx = 0, cy = 0;           // screen center of origin
    double yaw = 0.6, pitch = 0.45;  // orbit angles (3D mode)
    double panu = 0, panv = 0;       // plane-mode pan (meters)
  };
  QPointF project(double x, double y, double z, const Projection& pr) const;
  void computeProjection(Projection& pr, const QRectF& area) const;

  std::vector<TrajPoint> pts_;
  Plane plane_ = Plane::View3D;
  bool use_cm_ = false;
  double zoom_ = 1.0;
  double yaw_ = 0.6, pitch_ = 0.45;
  double panu_ = 0, panv_ = 0;
  QPointF last_mouse_;
  bool dragging_ = false;
};
