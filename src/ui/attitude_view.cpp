#include "attitude_view.h"

#include <Eigen/Geometry>
#include <QFontMetrics>

namespace {
QColor stateColor(const QString& s) {
  if (s == QStringLiteral("Running")) return QColor(0x2e, 0x8b, 0x57);
  if (s == QStringLiteral("Initializing")) return QColor(0xd9, 0x8e, 0x1b);
  if (s == QStringLiteral("Invalid")) return QColor(0xc0, 0x39, 0x2b);
  if (s == QStringLiteral("Stopped")) return QColor(0x7f, 0x8c, 0x8d);
  return QColor(0x55, 0x66, 0x77);
}
QString fmt(double v, int prec = 4) { return QString::number(v, 'f', prec); }

// ZYX euler from Hamilton wxyz quaternion, degrees.
void quatToEuler(double qw, double qx, double qy, double qz, double& roll, double& pitch,
                 double& yaw) {
  const Eigen::Quaterniond q(qw, qx, qy, qz);
  const Eigen::Matrix3d R = q.toRotationMatrix();
  roll = std::atan2(R(2, 1), R(2, 2)) * 180.0 / M_PI;
  pitch = std::atan2(-R(2, 0), std::sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2))) * 180.0 / M_PI;
  yaw = std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI;
}
}  // namespace

AttitudeView::AttitudeView(QWidget* parent) : QWidget(parent) {
  setMinimumWidth(360);
}

void AttitudeView::setSnapshot(const NavSnapshot& s) {
  snap_ = s;
  update();
}

void AttitudeView::drawTriad(QPainter& g, const QRectF& box, const Eigen::Matrix3d& R,
                             const QString& title) {
  g.save();
  g.setRenderHint(QPainter::Antialiasing);
  const QPointF c = box.center();
  const double L = box.width() * 0.32;
  // simple isometric-ish projection: x right, y up, z out of screen slanted
  const Eigen::Vector3d ex(0.92, -0.30, 0.25), ey(0.30, 0.92, 0.25), ez(0.0, 0.30, 0.92);
  auto drawAxis = [&](const Eigen::Vector3d& v, const QColor& col, const QString& label) {
    const QPointF tip(c.x() + L * (ex.dot(v)), c.y() + L * (ey.dot(v) - ez.dot(v) * 0.6));
    QPen pen(col, 2.4);
    g.setPen(pen);
    g.drawLine(c, tip);
    g.setPen(QPen(col));
    g.drawText(tip + QPointF(4, -2), label);
  };
  // negative axes, faint
  auto faint = [&](const Eigen::Vector3d& v) {
    const QPointF tip(c.x() + L * 0.6 * (ex.dot(v)), c.y() + L * 0.6 * (ey.dot(v) - ez.dot(v) * 0.6));
    QPen pen(QColor(160, 170, 180), 1.2);
    g.setPen(pen);
    g.drawLine(c, tip);
  };
  faint(-Eigen::Vector3d::UnitX());
  faint(-Eigen::Vector3d::UnitY());
  faint(-Eigen::Vector3d::UnitZ());
  drawAxis(Eigen::Vector3d(R.col(0)), QColor(0xc0, 0x39, 0x2b), QStringLiteral("X"));
  drawAxis(Eigen::Vector3d(R.col(1)), QColor(0x27, 0x8a, 0x3a), QStringLiteral("Y"));
  drawAxis(Eigen::Vector3d(R.col(2)), QColor(0x1f, 0x5f, 0xc4), QStringLiteral("Z"));
  g.setPen(QPen(QColor(90, 100, 110)));
  g.drawText(box.topLeft() + QPointF(2, 12), title);
  g.restore();
}

void AttitudeView::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), QColor(0x1e, 0x22, 0x28));

  int y = 12;
  const int W = width();
  QFont f0 = font();
  f0.setPointSizeF(9.5);
  g.setFont(f0);

  // state badge
  const QColor sc = stateColor(snap_.state);
  QString badge = snap_.state;
  if (snap_.state == QStringLiteral("Initializing"))
    badge += QStringLiteral("  %1%").arg(int(snap_.init_progress * 100));
  g.setPen(Qt::NoPen);
  g.setBrush(sc);
  g.drawRoundedRect(QRectF(12, y, 120, 22), 5, 5);
  g.setPen(QColor(255, 255, 255));
  g.drawText(QRectF(12, y, 120, 22), Qt::AlignCenter, badge);
  // nav_valid badge
  g.setPen(Qt::NoPen);
  g.setBrush(snap_.valid ? QColor(0x2e, 0x8b, 0x57) : QColor(0x60, 0x30, 0x30));
  g.drawRoundedRect(QRectF(140, y, 96, 22), 5, 5);
  g.setPen(QColor(255, 255, 255));
  g.drawText(QRectF(140, y, 96, 22), Qt::AlignCenter,
             snap_.valid ? QStringLiteral("nav_valid") : QStringLiteral("invalid"));
  // stationary badge
  g.setPen(Qt::NoPen);
  g.setBrush(snap_.stationary ? QColor(0x1f, 0x5f, 0xc4) : QColor(0x55, 0x5f, 0x6b));
  g.drawRoundedRect(QRectF(244, y, 110, 22), 5, 5);
  g.setPen(QColor(255, 255, 255));
  g.drawText(QRectF(244, y, 110, 22), Qt::AlignCenter,
             snap_.stationary ? QStringLiteral("静止 SHOE") : QStringLiteral("移动"));
  y += 34;

  g.setPen(QColor(0xd8, 0xdc, 0xe0));
  g.drawText(QRectF(12, y, W - 24, 16), Qt::AlignLeft,
             QStringLiteral("算法: 15D_ALL_LIVE (15维ESKF+SHOE+ZUPT+ZARU+Gravity+固定Q)"));
  y += 22;

  if (!snap_.invalid_reason.isEmpty()) {
    g.setPen(QColor(0xe0, 0x6a, 0x5a));
    QString reason = snap_.invalid_reason;
    g.drawText(QRectF(12, y, W - 24, 32), Qt::TextWordWrap, QStringLiteral("失效原因: ") + reason);
    y += 36;
  }

  // triads
  Eigen::Quaterniond q(snap_.qw, snap_.qx, snap_.qy, snap_.qz);
  q.normalize();
  const Eigen::Matrix3d R = q.toRotationMatrix();
  drawTriad(g, QRectF(14, y, 110, 96), R, QStringLiteral("机体轴(世界系)"));
  drawTriad(g, QRectF(130, y, 110, 96), R.transpose(), QStringLiteral("世界轴(机体系)"));
  y += 100;

  double roll, pitch, yaw;
  quatToEuler(snap_.qw, snap_.qx, snap_.qy, snap_.qz, roll, pitch, yaw);
  g.setPen(QColor(0xd8, 0xdc, 0xe0));
  g.drawText(QRectF(250, y + 4, W - 262, 64), Qt::AlignLeft,
             QStringLiteral("Roll  %1°\nPitch %2°\nYaw   %3° (相对初始航向)")
                 .arg(fmt(roll, 1), fmt(pitch, 1), fmt(yaw, 1)));
  y += 78;

  auto line = [&](const QString& label, const QString& value, const QColor& col) {
    g.setPen(col);
    g.drawText(QRectF(12, y, W - 24, 16), Qt::AlignLeft,
               QStringLiteral("%1  %2").arg(label, value));
    y += 17;
  };
  line(QStringLiteral("位置 p [m]"),
       QStringLiteral("[%1, %2, %3]")
           .arg(fmt(snap_.p[0], 4), fmt(snap_.p[1], 4), fmt(snap_.p[2], 4)),
       QColor(0x7f, 0xd4, 0xa0));
  line(QStringLiteral("速度 v [m/s]"),
       QStringLiteral("[%1, %2, %3]")
           .arg(fmt(snap_.v[0], 4), fmt(snap_.v[1], 4), fmt(snap_.v[2], 4)),
       QColor(0x86, 0xb9, 0xf0));
  line(QStringLiteral("线性加计 [m/s²]"),
       QStringLiteral("[%1, %2, %3]")
           .arg(fmt(snap_.lin[0], 3), fmt(snap_.lin[1], 3), fmt(snap_.lin[2], 3)),
       QColor(0xd0, 0xc0, 0x90));
  line(QStringLiteral("ba [m/s²]"),
       QStringLiteral("[%1, %2, %3]")
           .arg(fmt(snap_.ba[0], 5), fmt(snap_.ba[1], 5), fmt(snap_.ba[2], 5)),
       QColor(0xaa, 0xaa, 0xaa));
  line(QStringLiteral("bg [rad/s]"),
       QStringLiteral("[%1, %2, %3]")
           .arg(fmt(snap_.bg[0], 5), fmt(snap_.bg[1], 5), fmt(snap_.bg[2], 5)),
       QColor(0xaa, 0xaa, 0xaa));
  y += 4;

  // SHOE score bar
  g.setPen(QColor(0xaa, 0xb0, 0xb6));
  g.drawText(QRectF(12, y, 200, 16), Qt::AlignLeft,
             QStringLiteral("SHOE 评分 %1 (阈值15)").arg(fmt(snap_.score, 2)));
  y += 16;
  g.setPen(Qt::NoPen);
  g.setBrush(QColor(0x33, 0x3a, 0x42));
  g.drawRoundedRect(QRectF(12, y, W - 24, 8), 3, 3);
  double frac = std::min(1.0, snap_.score / 15.0);
  g.setBrush(snap_.stationary ? QColor(0x2e, 0x8b, 0x57) : QColor(0xd9, 0x8e, 0x1b));
  g.drawRoundedRect(QRectF(12, y, (W - 24) * frac, 8), 3, 3);
  y += 16;

  line(QStringLiteral("位置 σ [m]"), fmt(snap_.sigma, 4), QColor(0xd8, 0xdc, 0xe0));
  line(QStringLiteral("t [s] / 频率 [Hz]"),
       QStringLiteral("%1 / %2").arg(fmt(snap_.t, 3), fmt(snap_.freq, 1)),
       QColor(0xd8, 0xdc, 0xe0));
  line(QStringLiteral("帧/丢帧/间隔"),
       QStringLiteral("%1 / %2 / %3")
           .arg(QString::number(snap_.frames), QString::number(snap_.dropped),
                QString::number(snap_.gaps)),
       QColor(0xd8, 0xdc, 0xe0));
  line(QStringLiteral("观测 接受 ZUPT/ZARU/Grav"),
       QStringLiteral("%1 / %2 / %3")
           .arg(QString::number(snap_.accepted[0]), QString::number(snap_.accepted[1]),
                QString::number(snap_.accepted[2])),
       QColor(0xd8, 0xdc, 0xe0));
  line(QStringLiteral("观测 拒绝 ZUPT/ZARU/Grav"),
       QStringLiteral("%1 / %2 / %3")
           .arg(QString::number(snap_.rejected[0]), QString::number(snap_.rejected[1]),
                QString::number(snap_.rejected[2])),
       QColor(0xd8, 0xdc, 0xe0));
  if (!snap_.source.isEmpty())
    line(QStringLiteral("输入源"), snap_.source, QColor(0x9a, 0xa2, 0xaa));
}
