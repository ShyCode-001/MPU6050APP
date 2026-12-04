#include "nav_worker.h"

#include <QElapsedTimer>
#include <algorithm>
#include <utility>

using namespace mpu;

namespace {
// Initialization quality gate. Uses only already received samples. Thresholds
// are ~5x looser than the measured statistics of the qualified reference
// recording (gyro std <= 0.0026 rad/s, acc axis std <= 0.053 m/s^2,
// |am|-g <= 0.12 m/s^2), so qualified data passes and Navigator numerics stay
// identical to the reference replay.
constexpr int    INIT_MIN_SAMPLES    = 300;
constexpr double GYRO_MEAN_MAX       = 0.02;   // rad/s per axis
constexpr double GYRO_STD_MAX        = 0.02;   // rad/s per axis
constexpr double ACC_NORM_DEV_MAX    = 0.5;    // | |am| - g |
constexpr double ACC_STD_MAX         = 0.3;    // m/s^2 per axis
constexpr double EXPECTED_INIT_FRAMES = 500.0; // 500 Hz * 1 s
}  // namespace

NavWorker::NavWorker(QObject* parent) : QObject(parent) {}

QString NavWorker::stateNameOf(State s) {
  switch (s) {
    case State::Idle: return QStringLiteral("Idle");
    case State::Initializing: return QStringLiteral("Initializing");
    case State::Running: return QStringLiteral("Running");
    case State::Invalid: return QStringLiteral("Invalid");
    case State::Stopped: return QStringLiteral("Stopped");
  }
  return QStringLiteral("Idle");
}

NavSnapshot NavWorker::snapshot() const {
  QMutexLocker lk(&mtx_);
  return snap_;
}
std::vector<TrajPoint> NavWorker::takePendingTraj() {
  QMutexLocker lk(&mtx_);
  return std::exchange(pending_traj_, {});
}
std::vector<PlotPoint> NavWorker::takePendingPlot() {
  QMutexLocker lk(&mtx_);
  return std::exchange(pending_plot_, {});
}

void NavWorker::start(const NavStartConfig& c) {
  session_++;
  cfg_ = Config{};
  cfg_.g = c.g;
  cfg_.nominalDt = c.nominal_dt;
  cfg_.maxDt = c.max_dt;
  cfg_.positionCorrectionTau = c.position_tau;
  cfg_.scale = c.calib.scale;
  cfg_.offset = c.calib.offset;
  nav_ = std::make_unique<Navigator>(cfg_);
  state_ = State::Initializing;
  accepting_ = true;
  invalid_reason_.clear();
  source_ = c.source_name;
  init_buf_.clear();
  have_first_ts_ = false;
  frames_ = dropped_ = gaps_ = 0;
  have_last_ts_ = false;
  arrival_win_.clear();
  arrival_clk_.invalidate();
  {
    QMutexLocker lk(&mtx_);
    pending_traj_.clear();
    pending_plot_.clear();
    snap_ = NavSnapshot{};
    snap_.state = stateNameOf(state_);
    snap_.session = session_;
    snap_.source = source_;
  }
}

void NavWorker::stop() {
  accepting_ = false;
  if (state_ == State::Initializing || state_ == State::Running || state_ == State::Invalid) {
    state_ = State::Stopped;
    QMutexLocker lk(&mtx_);
    snap_.state = stateNameOf(state_);
  }
}

void NavWorker::reset() {
  accepting_ = false;
  nav_.reset();
  state_ = State::Idle;
  invalid_reason_.clear();
  init_buf_.clear();
  frames_ = dropped_ = gaps_ = 0;
  have_first_ts_ = have_last_ts_ = false;
  {
    QMutexLocker lk(&mtx_);
    pending_traj_.clear();
    pending_plot_.clear();
    snap_ = NavSnapshot{};
    snap_.state = stateNameOf(state_);
    snap_.session = session_;
  }
}

void NavWorker::setTau(double tau) {
  cfg_.positionCorrectionTau = tau;
  if (nav_) nav_->setProgressiveTau(tau);
}

void NavWorker::invalidateSession(const QString& reason) {
  if (nav_) nav_->invalidate();
  state_ = State::Invalid;
  invalid_reason_ = reason;
  emit invalidated(reason);
}

bool NavWorker::checkInitQuality(std::string& err) const {
  const size_t n = init_buf_.size();
  if (int(n) < INIT_MIN_SAMPLES) {
    err = "样本数不足 " + std::to_string(n) + " < " + std::to_string(INIT_MIN_SAMPLES);
    return false;
  }
  Eigen::Vector3d am = Eigen::Vector3d::Zero(), wm = Eigen::Vector3d::Zero();
  Eigen::Vector3d asq = Eigen::Vector3d::Zero(), wsq = Eigen::Vector3d::Zero();
  for (const auto& r : init_buf_) {
    am += r.s.a;
    wm += r.s.w;
    asq += r.s.a.cwiseProduct(r.s.a);
    wsq += r.s.w.cwiseProduct(r.s.w);
  }
  const double dn = double(n);
  am /= dn;
  wm /= dn;
  Eigen::Vector3d astd = (asq / dn - am.cwiseProduct(am)).cwiseMax(0).cwiseSqrt();
  Eigen::Vector3d wstd = (wsq / dn - wm.cwiseProduct(wm)).cwiseMax(0).cwiseSqrt();
  if (wm.cwiseAbs().maxCoeff() > GYRO_MEAN_MAX) {
    err = "陀螺初始化均值过大 " + std::to_string(wm.cwiseAbs().maxCoeff()) + " rad/s";
    return false;
  }
  if (wstd.maxCoeff() > GYRO_STD_MAX) {
    err = "陀螺初始化波动过大 " + std::to_string(wstd.maxCoeff()) + " rad/s";
    return false;
  }
  if (std::abs(am.norm() - cfg_.g) > ACC_NORM_DEV_MAX) {
    err = "加计模长偏离重力 " + std::to_string(am.norm() - cfg_.g) + " m/s^2";
    return false;
  }
  if (astd.maxCoeff() > ACC_STD_MAX) {
    err = "加计初始化波动过大 " + std::to_string(astd.maxCoeff()) + " m/s^2";
    return false;
  }
  return true;
}

void NavWorker::onFrame(const FrameData& f) {
  static bool dbg_first = qEnvironmentVariableIsSet("MPU_DEBUG");
  if (dbg_first && frames_ == 0) fprintf(stderr, "[dbg] nav first frame\n");
  if (!accepting_) return;  // old-session queued frames are dropped

  if (!arrival_clk_.isValid()) arrival_clk_.start();
  arrival_win_.push_back(double(arrival_clk_.elapsed()) / 1e3);
  while (!arrival_win_.empty() && arrival_win_.front() < arrival_win_.back() - 1.0)
    arrival_win_.pop_front();

  if (f.ts_reset) {
    invalidateSession(QStringLiteral("MCU时间戳复位"));
  }
  if (f.flags & (protocol::FLAG_DT_INVALID | protocol::FLAG_GYRO_SAT | protocol::FLAG_ACC_SAT |
                 protocol::FLAG_ACC_RANGE | protocol::FLAG_I2C_ERROR)) {
    QStringList bad;
    if (f.flags & protocol::FLAG_DT_INVALID) bad << QStringLiteral("dt_invalid");
    if (f.flags & protocol::FLAG_GYRO_SAT) bad << QStringLiteral("gyro_sat");
    if (f.flags & protocol::FLAG_ACC_SAT) bad << QStringLiteral("acc_sat");
    if (f.flags & protocol::FLAG_ACC_RANGE) bad << QStringLiteral("acc_range");
    if (f.flags & protocol::FLAG_I2C_ERROR) bad << QStringLiteral("i2c_error");
    invalidateSession(QStringLiteral("flags 异常: ") + bad.join(QLatin1Char(',')));
  }

  if (have_last_ts_ && f.ts_us <= last_ts_) dropped_++;
  if (have_last_ts_ && double(f.ts_us - last_ts_) * 1e-6 > cfg_.nominalDt + 1e-5) gaps_++;

  Sample s;
  s.ts = f.ts_us;
  s.a = Eigen::Vector3d(f.ax, f.ay, f.az);
  s.w = Eigen::Vector3d(f.gx, f.gy, f.gz);
  frames_++;
  last_ts_ = f.ts_us;
  have_last_ts_ = true;

  if (state_ == State::Initializing) {
    if (!have_first_ts_) {
      first_ts_ = f.ts_us;
      have_first_ts_ = true;
    }
    init_buf_.push_back({f, s});
    if (double(f.ts_us - first_ts_) * 1e-6 >= cfg_.initSec) {
      std::string err;
      if (!checkInitQuality(err)) {
        init_buf_.clear();
        invalidateSession(QStringLiteral("初始化质量不合格: ") + QString::fromStdString(err));
        return;
      }
      state_ = State::Running;
      for (const auto& r : init_buf_) processFrame(r.f, r.s);  // Navigator collects its own init
      init_buf_.clear();
      QMutexLocker lk(&mtx_);
      snap_.init_progress = 1.0;
    } else {
      QMutexLocker lk(&mtx_);
      snap_.init_progress = std::min(1.0, double(init_buf_.size()) / EXPECTED_INIT_FRAMES);
    }
    return;
  }
  if (state_ == State::Running || state_ == State::Invalid) processFrame(f, s);
}

void NavWorker::processFrame(const FrameData& f, const Sample& s) {
  Output o = nav_->push(s);
  if (nav_->isInvalid() && state_ == State::Running) {
    state_ = State::Invalid;
    invalid_reason_ = QStringLiteral("导航失效(非有限样本/间隔过大/滤波失败)");
    emit invalidated(invalid_reason_);
  }
  const bool session_live = !nav_->isInvalid();

  const Eigen::Vector3d cal = cfg_.scale.cwiseProduct(s.a) + cfg_.offset;

  CsvRow row;
  row.ts_us = f.ts_us;
  row.seq = f.seq;
  row.flags = f.flags;
  row.dt = o.dt;
  row.raw[0] = f.ax; row.raw[1] = f.ay; row.raw[2] = f.az;
  row.raw[3] = f.gx; row.raw[4] = f.gy; row.raw[5] = f.gz;
  row.fwq[0] = f.has_fq ? f.qw : 0; row.fwq[1] = f.has_fq ? f.qx : 0;
  row.fwq[2] = f.has_fq ? f.qy : 0; row.fwq[3] = f.has_fq ? f.qz : 0;
  row.cal[0] = cal.x(); row.cal[1] = cal.y(); row.cal[2] = cal.z();
  row.cal[3] = f.gx; row.cal[4] = f.gy; row.cal[5] = f.gz;
  row.p[0] = o.p.x(); row.p[1] = o.p.y(); row.p[2] = o.p.z();
  row.v[0] = o.v.x(); row.v[1] = o.v.y(); row.v[2] = o.v.z();
  row.q[0] = o.q.w(); row.q[1] = o.q.x(); row.q[2] = o.q.y(); row.q[3] = o.q.z();
  row.ba[0] = o.ba.x(); row.ba[1] = o.ba.y(); row.ba[2] = o.ba.z();
  row.bg[0] = o.bg.x(); row.bg[1] = o.bg.y(); row.bg[2] = o.bg.z();
  row.lin[0] = o.lin.x(); row.lin[1] = o.lin.y(); row.lin[2] = o.lin.z();
  for (int i = 0; i < 15; ++i) row.pdiag[i] = o.pdiag[i];
  row.ahrs_accepted = o.ahrsAccepted ? 1 : 0;
  row.ahrs_fb[0] = o.ahrsFeedback.x();
  row.ahrs_fb[1] = o.ahrsFeedback.y();
  row.ahrs_fb[2] = o.ahrsFeedback.z();
  row.ahrs_norm_err = o.ahrsNormErr;
  row.ahrs_angle_deg = o.ahrsAngleDeg;
  row.p_int[0] = o.p.x(); row.p_int[1] = o.p.y(); row.p_int[2] = o.p.z();
  row.p_out3[0] = o.pOutput.x(); row.p_out3[1] = o.pOutput.y(); row.p_out3[2] = o.pOutput.z();
  row.p_pend[0] = o.pPending.x(); row.p_pend[1] = o.pPending.y(); row.p_pend[2] = o.pPending.z();
  row.obs_dp3[0] = o.obsDp.x(); row.obs_dp3[1] = o.obsDp.y(); row.obs_dp3[2] = o.obsDp.z();
  row.rel_dp3[0] = o.releasedDp.x(); row.rel_dp3[1] = o.releasedDp.y(); row.rel_dp3[2] = o.releasedDp.z();
  row.nav_freq = row.out_freq = o.navDt > 0 ? 1.0 / o.navDt : 0.0;
  row.preint_frames = o.preintFrames;
  row.preint_dt = o.preintDt;
  row.corr_tau = cfg_.positionCorrectionTau;
  // displayed position = progressively corrected output (pOutput == internal p
  // in legacy mode); velocity/attitude remain the internal ESKF state
  row.p[0] = o.pOutput.x(); row.p[1] = o.pOutput.y(); row.p[2] = o.pOutput.z();
  row.sigma = o.sigma;
  row.score = o.score;
  row.stationary = o.stationary ? 1 : 0;
  row.freq = arrival_win_.size() >= 2
                 ? double(arrival_win_.size()) /
                       std::max(0.001, arrival_win_.back() - arrival_win_.front())
                 : 0.0;
  row.imu_freq = row.freq;
  for (const auto& lg : o.obs) {
    row.obs_triggered[lg.type] = 1;
    row.obs_nis[lg.type] = lg.nis;
    if (lg.pending) continue;  // trigger bookkeeping only; result lands at the nav boundary
    if (lg.accepted) {
      row.obs_accepted[lg.type] = 1;
      row.obs_dp[lg.type][0] = lg.dp.x();
      row.obs_dp[lg.type][1] = lg.dp.y();
      row.obs_dp[lg.type][2] = lg.dp.z();
    } else {
      row.obs_rejected[lg.type] = 1;
    }
  }
  row.nav_valid = (o.initialized && o.valid && state_ == State::Running) ? 1 : 0;
  row.invalid_reason = invalid_reason_.toStdString();
  row.algo_version = cfg_.navigationUpdateHz > 0 ? "15D_PREINT_PROG_V3"
                     : (cfg_.enableAhrsFeedback ? "15D_ALL_AHRS_V2" : "15D_ALL_LIVE");

  if (session_live && o.initialized && o.boundary) {
    // V3: trajectory/plot points are fed at the 50Hz nav output boundaries
    // only (o.boundary is always true in legacy 500Hz mode).
    TrajPoint tp;
    tp.t = o.t;
    tp.p[0] = o.pOutput.x(); tp.p[1] = o.pOutput.y(); tp.p[2] = o.pOutput.z();
    tp.valid = o.valid;
    PlotPoint pp;
    pp.t = o.t;
    pp.raw[0] = f.ax; pp.raw[1] = f.ay; pp.raw[2] = f.az;
    pp.raw[3] = f.gx; pp.raw[4] = f.gy; pp.raw[5] = f.gz;
    pp.cal[0] = cal.x(); pp.cal[1] = cal.y(); pp.cal[2] = cal.z();
    pp.cal[3] = f.gx; pp.cal[4] = f.gy; pp.cal[5] = f.gz;
    pp.lin[0] = o.lin.x(); pp.lin[1] = o.lin.y(); pp.lin[2] = o.lin.z();
    pp.v[0] = o.v.x(); pp.v[1] = o.v.y(); pp.v[2] = o.v.z();
    pp.p[0] = o.pOutput.x(); pp.p[1] = o.pOutput.y(); pp.p[2] = o.pOutput.z();
    pp.score = o.score;
    pp.sigma = o.sigma;
    pp.stationary = o.stationary;
    pp.valid = tp.valid;
    QMutexLocker lk(&mtx_);
    pending_traj_.push_back(tp);
    pending_plot_.push_back(pp);
  }

  {
    QMutexLocker lk(&mtx_);
    snap_.state = stateNameOf(state_);
    snap_.session = session_;
    snap_.initialized = o.initialized;
    snap_.valid = o.initialized && o.valid && state_ == State::Running;
    snap_.stationary = o.stationary;
    snap_.t = o.t;
    snap_.sigma = o.sigma;
    snap_.score = o.score;
    snap_.p[0] = o.pOutput.x(); snap_.p[1] = o.pOutput.y(); snap_.p[2] = o.pOutput.z();
    snap_.v[0] = o.v.x(); snap_.v[1] = o.v.y(); snap_.v[2] = o.v.z();
    snap_.lin[0] = o.lin.x(); snap_.lin[1] = o.lin.y(); snap_.lin[2] = o.lin.z();
    snap_.ba[0] = o.ba.x(); snap_.ba[1] = o.ba.y(); snap_.ba[2] = o.ba.z();
    snap_.bg[0] = o.bg.x(); snap_.bg[1] = o.bg.y(); snap_.bg[2] = o.bg.z();
    snap_.qw = o.q.w(); snap_.qx = o.q.x(); snap_.qy = o.q.y(); snap_.qz = o.q.z();
    for (int i = 0; i < 3; ++i) {
      snap_.accepted[i] = o.accepted[i];
      snap_.rejected[i] = o.rejected[i];
    }
    snap_.freq = row.freq;
    snap_.frames = frames_;
    snap_.dropped = dropped_;
    snap_.gaps = gaps_;
    snap_.invalid_reason = invalid_reason_;
    snap_.last_seq = f.seq;
    snap_.last_flags = f.flags;
    snap_.source = source_;
  }
  emit rowLogged(row);
}

void NavWorker::onInputFinished() {
  if (qEnvironmentVariableIsSet("MPU_DEBUG")) fprintf(stderr, "[dbg] nav drained frames=%llu\n", (unsigned long long)frames_);
  // Queued after the last frameReady of the current input source; because the
  // connection is ordered, every queued frame has been processed by now.
  emit drained(uint64_t(frames_));
}
