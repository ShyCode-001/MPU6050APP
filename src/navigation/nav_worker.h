#pragma once
// NavWorker: the single navigation entry point of the application.
//
// Serial frames (SerialWorker) and CSV replay frames (ReplayWorker) are both
// delivered, in order, to NavWorker::onFrame, which is the only caller of
// Navigator::push. One algorithm (15D_ALL_LIVE) serves live and replayed
// input; queues are ordered, nothing is coalesced. The navigator thread keeps
// the full trajectory of the running session; the GUI pulls pending batches
// at 40-60 Hz via takePendingTraj()/takePendingPlot() and never treats the
// snapshot rate as the trajectory rate. Row logging goes through a queued
// signal so disk I/O never blocks the navigation thread.
#include <QElapsedTimer>
#include <QMutex>
#include <QObject>
#include <QString>
#include <deque>
#include <memory>
#include <vector>

#include "calibration/calibration.h"
#include "communication/protocol.h"
#include "core/nav_core.h"
#include "io/csv_io.h"

struct FrameData {
  uint64_t ts_us = 0;
  uint16_t seq = 0;
  uint16_t flags = 0;
  bool ts_reset = false;
  double ax = 0, ay = 0, az = 0;
  double gx = 0, gy = 0, gz = 0;
  double qw = 0, qx = 0, qy = 0, qz = 0;
  bool has_fq = false;
};
Q_DECLARE_METATYPE(FrameData)

struct SerialConfig {
  QString port_name;
  qint32 baud = 921600;
};
Q_DECLARE_METATYPE(SerialConfig)

struct NavStartConfig {
  mpu::CalibParams calib;
  double g = 9.80665;
  double nominal_dt = 0.002;
  double max_dt = 0.1;   // gap beyond this invalidates the session
  double position_tau = 0.5;  // V3 progressive-correction tau (s)
  QString source_name;   // "serial:<port>" or "csv:<path>" for the session log
};
Q_DECLARE_METATYPE(NavStartConfig)

struct TrajPoint {
  double t = 0;
  double p[3] = {0};
  bool valid = true;
};

struct PlotPoint {
  double t = 0;
  double raw[6] = {0};
  double cal[6] = {0};
  double lin[3] = {0};
  double v[3] = {0};
  double p[3] = {0};
  double score = 0, sigma = 0;
  bool stationary = false, valid = false;
};

struct NavSnapshot {
  QString state;             // Idle / Initializing / Running / Invalid / Stopped
  int session = 0;
  bool initialized = false, valid = false, stationary = false;
  double t = 0, sigma = 0, score = 0;
  double p[3] = {0}, v[3] = {0}, lin[3] = {0}, ba[3] = {0}, bg[3] = {0};
  double qw = 1, qx = 0, qy = 0, qz = 0;
  int accepted[3] = {0}, rejected[3] = {0};
  double freq = 0;
  uint64_t frames = 0, dropped = 0, gaps = 0;
  double init_progress = 0;   // 0..1 during Initializing
  QString invalid_reason;
  uint16_t last_seq = 0, last_flags = 0;
  QString source;
};

class NavWorker : public QObject {
  Q_OBJECT
 public:
  explicit NavWorker(QObject* parent = nullptr);

 public slots:
  void start(const NavStartConfig& cfg);
  void stop();   // end session: stop integration immediately, keep display
  void reset();  // clear session, back to Idle; new origin requires start()
  void setTau(double tau);  // live progressive-correction tau (s)
  void onFrame(const FrameData& f);
  void onInputFinished();

 signals:
  void rowLogged(const mpu::CsvRow& row);
  void invalidated(const QString& reason);
  void drained(uint64_t total_frames);

 public:
  NavSnapshot snapshot() const;
  std::vector<TrajPoint> takePendingTraj();
  std::vector<PlotPoint> takePendingPlot();

 private:
  enum class State { Idle, Initializing, Running, Invalid, Stopped };
  static QString stateNameOf(State s);
  struct InitRec {
    FrameData f;
    mpu::Sample s;
  };
  void processFrame(const FrameData& f, const mpu::Sample& s);
  void invalidateSession(const QString& reason);
  bool checkInitQuality(std::string& err) const;

  mpu::Config cfg_;
  std::unique_ptr<mpu::Navigator> nav_;
  State state_ = State::Idle;
  int session_ = 0;
  bool accepting_ = false;
  QString invalid_reason_;
  QString source_;

  // initialization gating (uses only already received samples)
  std::vector<InitRec> init_buf_;
  uint64_t first_ts_ = 0;
  bool have_first_ts_ = false;

  // stats
  uint64_t frames_ = 0, dropped_ = 0, gaps_ = 0;
  uint64_t last_ts_ = 0;
  bool have_last_ts_ = false;
  std::deque<double> arrival_win_;  // wall seconds of recent arrivals
  QElapsedTimer arrival_clk_;

  // outputs
  mutable QMutex mtx_;
  NavSnapshot snap_;
  std::vector<TrajPoint> pending_traj_;
  std::vector<PlotPoint> pending_plot_;
};
