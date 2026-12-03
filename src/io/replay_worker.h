#pragma once
// CSV replay worker: reads a raw recording (ts_us, seq, flags, ax..gz) and
// feeds the same FrameData pipeline as the serial worker — same NavWorker,
// same algorithm, ordered queue, dt preserved. Two modes:
//   realtime: paced by sample timestamps (speed multiplier, default 1x)
//   fast:     as fast as the queue drains (batched per event-loop iteration)
#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QTimer>
#include <vector>

#include "io/csv_io.h"
#include "navigation/nav_worker.h"  // FrameData

class ReplayWorker : public QObject {
  Q_OBJECT
 public:
  explicit ReplayWorker(QObject* parent = nullptr);

 public slots:
  void start(const QString& path, bool realtime, double speed);
  void stop();

 signals:
  void frameReady(const FrameData& f);
  void progress(double fraction, double t_s);
  void finished(bool ok, const QString& message);
  void loaded(int frames, double duration_s);

 private slots:
  void pump();

 private:
  std::vector<mpu::RawSample> data_;
  size_t idx_ = 0;
  bool realtime_ = false;
  double speed_ = 1.0;
  uint64_t t0_us_ = 0;
  QTimer timer_;
  QElapsedTimer clock_;
  bool running_ = false;
};
