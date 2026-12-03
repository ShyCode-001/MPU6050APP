#include "trajectory_view.h"

#include <Eigen/Dense>
#include <QMouseEvent>
#include <QPainter>
#include <algorithm>
#include <cmath>

TrajectoryView::TrajectoryView(QWidget* parent) : QWidget(parent) {
  setMouseTracking(true);
  setAttribute(Qt::WA_OpaquePaintEvent);
  setMinimumSize(420, 360);
}

void TrajectoryView::appendPoints(const std::vector<TrajPoint>& pts) {
  pts_.insert(pts_.end(), pts.begin(), pts.end());
  update();
}

void TrajectoryView::clearPath() {
  pts_.clear();
  update();
}

void TrajectoryView::setPlane(Plane p) {
  plane_ = p;
  update();
}

void TrajectoryView::setUseCm(bool cm) {
  use_cm_ = cm;
  update();
}

QPointF TrajectoryView::project(double x, double y, double z, const Projection& pr) const {
  double u, v;
  switch (plane_) {
    case Plane::XY: u = x + pr.panu; v = y + pr.panv; break;
    case Plane::XZ: u = x + pr.panu; v = z + pr.panv; break;
    case Plane::YZ: u = y + pr.panu; v = z + pr.panv; break;
    default: {
      const double cy = std::cos(pr.yaw), sy = std::sin(pr.yaw);
      const double cp = std::cos(pr.pitch), sp = std::sin(pr.pitch);
      // rotate about Z (yaw), then tilt down by pitch
      const double x1 = cy * x - sy * y;
      const double y1 = sy * x + cy * y;
      const double z1 = z;
      const double y2 = cp * y1 - sp * z1;
      const double z2 = sp * y1 + cp * z1;
      u = x1 + pr.panu;
      v = z2 - y2 * 0.55 + pr.panv;  // mild perspective-free depth cue
      break;
    }
  }
  return QPointF(pr.cx + u * pr.scale, pr.cy - v * pr.scale);
}

void TrajectoryView::computeProjection(Projection& pr, const QRectF& area) const {
  // data bounds + origin, keep axes visible; scale from 3D extents (equal axes)
  double minv[3] = {-0.05, -0.05, -0.05}, maxv[3] = {0.05, 0.05, 0.05};
  for (const auto& t : pts_) {
    for (int i = 0; i < 3; ++i) {
      minv[i] = std::min(minv[i], t.p[i]);
      maxv[i] = std::max(maxv[i], t.p[i]);
    }
  }
  double span = std::max({maxv[0] - minv[0], maxv[1] - minv[1], maxv[2] - minv[2], 0.1});
  if (plane_ == Plane::View3D) span *= 1.45;  // leave room for orbit depth
  // equal scale: same px/m for all axes
  const double base_scale = std::min(area.width(), area.height()) / span;
  pr.scale = base_scale * zoom_;
  pr.cx = area.center().x();
  pr.cy = area.center().y();
  pr.yaw = yaw_;
  pr.pitch = pitch_;
  pr.panu = panu_;
  pr.panv = panv_;
}

void TrajectoryView::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.setRenderHint(QPainter::Antialiasing);
  g.fillRect(rect(), QColor(0x17, 0x1b, 0x21));

  Projection pr;
  computeProjection(pr, QRectF(rect()));
  const double unit = use_cm_ ? 100.0 : 1.0;
  const QString u = use_cm_ ? QStringLiteral("cm") : QStringLiteral("m");

  // axes through origin
  auto axis = [&](int i, const QColor& col, const QString& lbl) {
    Eigen::Vector3d a = Eigen::Vector3d::Zero(), b = Eigen::Vector3d::Zero();
    b[i] = 0.25;
    QPen pen(col, 2);
    g.setPen(pen);
    g.drawLine(project(a.x(), a.y(), a.z(), pr), project(b.x(), b.y(), b.z(), pr));
    g.drawText(project(b.x(), b.y(), b.z(), pr) + QPointF(4, -4), lbl);
  };
  axis(0, QColor(0xc0, 0x39, 0x2b), QStringLiteral("X[%1]").arg(u));
  axis(1, QColor(0x27, 0x8a, 0x3a), QStringLiteral("Y[%1]").arg(u));
  axis(2, QColor(0x1f, 0x5f, 0xc4), QStringLiteral("Z[%1]").arg(u));

  // trajectory: valid segments solid green->current, invalid gray broken
  if (!pts_.empty()) {
    for (size_t i = 1; i < pts_.size(); ++i) {
      const TrajPoint& a = pts_[i - 1];
      const TrajPoint& b = pts_[i];
      const bool seg_valid = a.valid && b.valid;
      QPen pen(seg_valid ? QColor(0x35, 0xc4, 0x7a) : QColor(0x6a, 0x74, 0x80),
               seg_valid ? 1.6 : 1.2);
      if (!seg_valid) pen.setStyle(Qt::DotLine);
      g.setPen(pen);
      const QPointF pa = project(a.p[0], a.p[1], a.p[2], pr);
      const QPointF pb = project(b.p[0], b.p[1], b.p[2], pr);
      g.drawLine(pa, pb);
    }
    const TrajPoint& last = pts_.back();
    const QPointF pl = project(last.p[0], last.p[1], last.p[2], pr);
    g.setPen(Qt::NoPen);
    g.setBrush(last.valid ? QColor(0xff, 0xd6, 0x4a) : QColor(0x8a, 0x93, 0x9e));
    g.drawEllipse(pl, 5, 5);
  }

  // mode label
  QString mode = plane_ == Plane::View3D ? QStringLiteral("3D")
                 : plane_ == Plane::XY   ? QStringLiteral("XY")
                 : plane_ == Plane::XZ   ? QStringLiteral("XZ")
                                         : QStringLiteral("YZ");
  g.setPen(QColor(0xaa, 0xb2, 0xba));
  g.drawText(rect().adjusted(8, 6, -8, -6), Qt::AlignTop | Qt::AlignLeft,
             QStringLiteral("轨迹  视角:%1  单位:%2  点数:%3  拖动旋转/滚轮缩放")
                 .arg(mode, u, QString::number(pts_.size())));
}

void TrajectoryView::mousePressEvent(QMouseEvent* e) {
  dragging_ = true;
  last_mouse_ = e->position();
}

void TrajectoryView::mouseMoveEvent(QMouseEvent* e) {
  if (!dragging_) return;
  const QPointF d = e->position() - last_mouse_;
  last_mouse_ = e->position();
  if (plane_ == Plane::View3D) {
    yaw_ = std::fmod(yaw_ + d.x() * 0.01, 2 * M_PI);
    pitch_ = std::clamp(pitch_ + d.y() * 0.01, -1.4, 1.4);
  } else {
    Projection pr;
    computeProjection(pr, QRectF(rect()));
    panu_ -= d.x() / std::max(1e-9, pr.scale);
    panv_ += d.y() / std::max(1e-9, pr.scale);
  }
  update();
}

void TrajectoryView::mouseReleaseEvent(QMouseEvent*) {
  dragging_ = false;
}

void TrajectoryView::wheelEvent(QWheelEvent* e) {
  const double f = e->angleDelta().y() > 0 ? 1.15 : 1.0 / 1.15;
  zoom_ = std::clamp(zoom_ * f, 0.02, 200.0);
  update();
}
