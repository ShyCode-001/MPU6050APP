#pragma once
// Pure (Qt-free) CSV input/output shared by the replay harness, tests and the
// GUI recorder.
//
// Output CSV: one row per pushed frame with raw + calibrated IMU, firmware q,
// ESKF estimate, covariance diagonal, SHOE, observation details, validity.
// Input CSV: only ts_us, seq, flags, ax..az, gx..gz (+ optional firmware q for
// display comparison) are read; estimated columns of old recordings are never
// used as observations.
#include <Eigen/Dense>
#include <cstdint>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace mpu {

struct RawSample {
  uint64_t ts_us = 0;
  uint16_t seq = 0;
  uint16_t flags = 0;
  double ax = 0, ay = 0, az = 0;
  double gx = 0, gy = 0, gz = 0;
  double qw = 0, qx = 0, qy = 0, qz = 0;
  bool has_firmware_q = false;
};

// Loads raw samples; returns false and fills err on I/O or schema problems.
bool loadRawCsv(const std::string& path, std::vector<RawSample>& out, std::string& err);

struct CsvRow {
  uint64_t ts_us = 0;
  uint16_t seq = 0;
  uint16_t flags = 0;
  double dt = 0;
  double raw[6] = {0};        // ax ay az gx gy gz
  double fwq[4] = {0};        // firmware attitude (0 if absent)
  double cal[6] = {0};        // calibrated ax..az + raw gx..gz
  double p[3] = {0}, v[3] = {0}, q[4] = {1, 0, 0, 0};
  double ba[3] = {0}, bg[3] = {0}, lin[3] = {0};
  double pdiag[15] = {0};
  double sigma = 0, score = 0;
  int stationary = 0;
  // Per-observation bookkeeping (type 0=ZUPT 1=ZARU 2=Gravity):
  int obs_triggered[3] = {0}, obs_accepted[3] = {0}, obs_rejected[3] = {0};
  double obs_nis[3] = {0};         // NIS of the attempt in this frame, NaN if none
  double obs_dp[3][3] = {{0}};     // position delta applied by accepted observation
  // V2 AHRS feedback diagnostics of this frame's propagation step:
  int ahrs_accepted = 0;
  double ahrs_fb[3] = {0};         // corrective gyro rate applied to propagation
  double ahrs_norm_err = 0;        // | |f1| - g |, 0 when step skipped or feature off
  double ahrs_angle_deg = 0;       // gravity-direction angle, 0 when step skipped or feature off
  // V3 preintegration + progressive position correction diagnostics:
  double p_int[3] = {0};           // ESKF internal position
  double p_out3[3] = {0};          // progressively corrected output position
  double p_pend[3] = {0};          // pending (not yet released) position corrections
  double obs_dp3[3] = {0};         // position correction produced by observations at this nav update
  double rel_dp3[3] = {0};         // position correction released at this output step
  double imu_freq = 0, nav_freq = 0, out_freq = 0;
  long long preint_frames = 0;
  double preint_dt = 0, corr_tau = 0;
  int nav_valid = 0;
  std::string invalid_reason;
  std::string algo_version = "15D_ALL_LIVE";  // set per session by NavWorker
  double freq = 0;                 // measured input frequency at this frame
  static const char* header();
  std::string toLine() const;
};

class CsvWriter {
 public:
  bool open(const std::string& path, std::string& err);
  void writeComment(const std::string& line);  // "# ..." metadata lines before header
  void writeHeader();
  void writeRow(const CsvRow& row);
  void flush() { if (ofs_) ofs_->flush(); }
  void close() { if (ofs_) ofs_->close(); }
  bool is_open() const { return bool(ofs_); }
  CsvWriter() = default;
  ~CsvWriter() { close(); }
  CsvWriter(const CsvWriter&) = delete;
  CsvWriter& operator=(const CsvWriter&) = delete;

 private:
  std::unique_ptr<std::ofstream> ofs_;  // NOLINT: keep <memory> out; raw ptr is fine here
};

}  // namespace mpu
