#pragma once
// Left-hand live attitude card: state, p/v/lin, attitude (q -> euler, heading
// is relative to the initialization rotation, not absolute), body/world axis
// triads, SHOE score and stationary badge, sigma, nav_valid, init progress,
// observation counters.
#include <Eigen/Dense>
#include <QPainter>
#include <QWidget>

#include "navigation/nav_worker.h"

class AttitudeView : public QWidget {
  Q_OBJECT
 public:
  explicit AttitudeView(QWidget* parent = nullptr);
  void setSnapshot(const NavSnapshot& s);

 protected:
  void paintEvent(QPaintEvent*) override;

 private:
  void drawTriad(QPainter& g, const QRectF& box, const Eigen::Matrix3d& R, const QString& title);
  NavSnapshot snap_;
};
