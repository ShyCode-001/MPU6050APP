#include "replay_worker.h"

#include <QElapsedTimer>
#include <algorithm>

namespace {
// Realtime pacing granularity: one wall-clock tick emits all samples that are
// due; the 1 ms timer keeps jitter well below the 2 ms sample period.
constexpr int PACE_MS = 1;
}  // namespace

ReplayWorker::ReplayWorker(QObject* parent) : QObject(parent), timer_(this) {
  timer_.setInterval(PACE_MS);
  connect(&timer_, &QTimer::timeout, this, &ReplayWorker::pump);
}

void ReplayWorker::start(const QString& path, bool realtime, double speed) {
  stop();
  std::string err;
  if (!mpu::loadRawCsv(path.toStdString(), data_, err)) {
    data_.clear();
    emit finished(false, QString::fromStdString(err));
    return;
  }
  if (data_.size() < 2) {
    data_.clear();
    emit finished(false, QStringLiteral("CSV 帧数不足"));
    return;
  }
  idx_ = 0;
  realtime_ = realtime;
  speed_ = speed > 0 ? speed : 1.0;
  t0_us_ = data_.front().ts_us;
  clock_.invalidate();
  running_ = true;
  const double dur = double(data_.back().ts_us - t0_us_) * 1e-6;
  emit loaded(int(data_.size()), dur);
  if (qEnvironmentVariableIsSet("MPU_DEBUG")) fprintf(stderr, "[dbg] replay start n=%zu rt=%d\n", data_.size(), int(realtime_));
  timer_.start();
}

void ReplayWorker::stop() {
  if (!running_) return;
  running_ = false;
  timer_.stop();
  data_.clear();
  idx_ = 0;
}

void ReplayWorker::pump() {
  if (!running_ || data_.empty()) return;
  if (!realtime_) {
    // fast mode: emit a bounded batch per timer tick so the nav thread and GUI
    // stay responsive; order is preserved by the queued connections.
    const size_t batch = 400;
    const size_t end = std::min(idx_ + batch, data_.size());
    for (; idx_ < end; ++idx_) {
      const auto& s = data_[idx_];
      FrameData f;
      f.ts_us = s.ts_us;
      f.seq = s.seq;
      f.flags = s.flags;
      f.ax = s.ax; f.ay = s.ay; f.az = s.az;
      f.gx = s.gx; f.gy = s.gy; f.gz = s.gz;
      f.qw = s.qw; f.qx = s.qx; f.qy = s.qy; f.qz = s.qz;
      f.has_fq = s.has_firmware_q;
      emit frameReady(f);
    }
    emit progress(double(idx_) / double(data_.size()),
                  double(data_[idx_ - 1].ts_us - t0_us_) * 1e-6);
    if (idx_ >= data_.size()) {
      running_ = false;
      timer_.stop();
      if (qEnvironmentVariableIsSet("MPU_DEBUG")) fprintf(stderr, "[dbg] replay finished\n");
      emit finished(true, QStringLiteral("回放完成"));
    }
    return;
  }
  // realtime mode: pace by sample session time against a wall clock
  if (!clock_.isValid()) clock_.start();
  const double wall_s = double(clock_.elapsed()) / 1e3 * speed_;
  const double due_us = double(t0_us_) + wall_s * 1e6;
  size_t end = idx_;
  while (end < data_.size() && double(data_[end].ts_us) <= due_us) ++end;
  for (; idx_ < end; ++idx_) {
    const auto& s = data_[idx_];
    FrameData f;
    f.ts_us = s.ts_us;
    f.seq = s.seq;
    f.flags = s.flags;
    f.ax = s.ax; f.ay = s.ay; f.az = s.az;
    f.gx = s.gx; f.gy = s.gy; f.gz = s.gz;
    f.qw = s.qw; f.qx = s.qx; f.qy = s.qy; f.qz = s.qz;
    f.has_fq = s.has_firmware_q;
    emit frameReady(f);
  }
  if (idx_ < data_.size()) {
    emit progress(double(idx_) / double(data_.size()),
                  double(data_[idx_ - 1].ts_us - t0_us_) * 1e-6);
  } else {
    running_ = false;
    timer_.stop();
    emit finished(true, QStringLiteral("回放完成"));
  }
}
