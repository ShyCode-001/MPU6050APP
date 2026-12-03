#pragma once
// Bottom curves view: raw/calibrated acceleration, gyro, linear acceleration,
// velocity, position, SHOE score with stationary shading. Data is fed from
// NavWorker frame batches (full 500 Hz), the repaint is only display.
#include <QComboBox>
#include <QPainter>
#include <QWidget>
#include <deque>

#include "navigation/nav_worker.h"

class PlotView : public QWidget {
  Q_OBJECT
 public:
  explicit PlotView(QWidget* parent = nullptr);
  void appendPoints(const std::vector<PlotPoint>& pts);
  void clearPlots();

 private:
  void paintEvent(QPaintEvent*) override;
  void rebuildSeries();

  QComboBox* selector_;
  std::deque<PlotPoint> buf_;   // ring buffer, max 12 s at 500 Hz
  int selected_ = 0;
};
