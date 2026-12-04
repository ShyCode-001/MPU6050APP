#include "csv_io.h"

#include <cstdio>
#include <cstring>
#include <unordered_map>

namespace mpu {

static std::vector<std::string> splitCsv(const std::string& s) {
  std::vector<std::string> v;
  std::string x;
  for (char c : s) {
    if (c == ',') { v.push_back(x); x.clear(); }
    else x.push_back(c);
  }
  v.push_back(x);
  return v;
}

bool loadRawCsv(const std::string& path, std::vector<RawSample>& out, std::string& err) {
  std::ifstream in(path);
  if (!in) { err = "cannot open " + path; return false; }
  std::string line;
  if (!std::getline(in, line)) { err = "empty file " + path; return false; }
  auto head = splitCsv(line);
  std::unordered_map<std::string, size_t> col;
  for (size_t i = 0; i < head.size(); ++i) col[head[i]] = i;
  for (const char* k : {"ts_us", "ax", "ay", "az", "gx", "gy", "gz"})
    if (!col.count(k)) { err = std::string("missing column ") + k; return false; }
  bool has_seq = col.count("seq"), has_flags = col.count("flags"), has_q = col.count("qw");
  out.clear();
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    auto v = splitCsv(line);
    auto val = [&](const char* k) -> double { return std::stod(v.at(col.at(k))); };
    RawSample s;
    s.ts_us = std::stoull(v.at(col.at("ts_us")));
    if (has_seq) s.seq = uint16_t(std::stoul(v.at(col.at("seq"))));
    if (has_flags) s.flags = uint16_t(std::stoul(v.at(col.at("flags"))));
    s.ax = val("ax"); s.ay = val("ay"); s.az = val("az");
    s.gx = val("gx"); s.gy = val("gy"); s.gz = val("gz");
    if (has_q) {
      s.qw = val("qw"); s.qx = val("qx"); s.qy = val("qy"); s.qz = val("qz");
      s.has_firmware_q = true;
    }
    out.push_back(s);
  }
  return true;
}

static std::string num(double x) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.17g", x);
  return buf;
}
static std::string numi(long long x) { return std::to_string(x); }

const char* CsvRow::header() {
  return "ts_us,seq,flags,dt,"
         "raw_ax,raw_ay,raw_az,raw_gx,raw_gy,raw_gz,"
         "fw_qw,fw_qx,fw_qy,fw_qz,"
         "cal_ax,cal_ay,cal_az,cal_gx,cal_gy,cal_gz,"
         "px,py,pz,vx,vy,vz,qw,qx,qy,qz,"
         "ba_x,ba_y,ba_z,bg_x,bg_y,bg_z,"
         "lin_x,lin_y,lin_z,"
         "P00,P11,P22,P33,P44,P55,P66,P77,P88,P99,P1010,P1111,P1212,P1313,P1414,"
         "sigma,shoe_score,stationary,freq,"
         "zupt_trig,zupt_acc,zupt_rej,zupt_nis,zupt_dp_x,zupt_dp_y,zupt_dp_z,"
         "zaru_trig,zaru_acc,zaru_rej,zaru_nis,zaru_dp_x,zaru_dp_y,zaru_dp_z,"
         "grav_trig,grav_acc,grav_rej,grav_nis,grav_dp_x,grav_dp_y,grav_dp_z,"
         "ahrs_feedback_accepted,ahrs_feedback_x,ahrs_feedback_y,ahrs_feedback_z,"
         "ahrs_acc_norm_error,ahrs_gravity_angle_deg,"
         "p_internal_x,p_internal_y,p_internal_z,"
         "p_output_x,p_output_y,p_output_z,"
         "p_pending_x,p_pending_y,p_pending_z,"
         "dp_x,dp_y,dp_z,released_dp_x,released_dp_y,released_dp_z,"
         "imu_freq,nav_freq,output_freq,preintegration_frames,preintegration_dt,position_correction_tau,"
         "nav_valid,invalid_reason,algo_version";
}

std::string CsvRow::toLine() const {
  std::string s;
  auto app = [&](const std::string& x) { s += x; s += ','; };
  app(numi(static_cast<long long>(ts_us))); app(numi(seq)); app(numi(flags)); app(num(dt));
  for (double x : raw) app(num(x));
  for (double x : fwq) app(num(x));
  for (double x : cal) app(num(x));
  for (double x : p) app(num(x));
  for (double x : v) app(num(x));
  for (double x : q) app(num(x));
  for (double x : ba) app(num(x));
  for (double x : bg) app(num(x));
  for (double x : lin) app(num(x));
  for (double x : pdiag) app(num(x));
  app(num(sigma)); app(num(score)); app(numi(stationary)); app(num(freq));
  for (int i = 0; i < 3; ++i) {
    static const char* names[3] = {"zupt", "zaru", "grav"};
    (void)names;
    app(numi(obs_triggered[i])); app(numi(obs_accepted[i])); app(numi(obs_rejected[i]));
    app(num(obs_nis[i]));
    app(num(obs_dp[i][0])); app(num(obs_dp[i][1])); app(num(obs_dp[i][2]));
  }
  app(numi(ahrs_accepted));
  app(num(ahrs_fb[0])); app(num(ahrs_fb[1])); app(num(ahrs_fb[2]));
  app(num(ahrs_norm_err)); app(num(ahrs_angle_deg));
  for (double x : p_int) app(num(x));
  for (double x : p_out3) app(num(x));
  for (double x : p_pend) app(num(x));
  for (double x : obs_dp3) app(num(x));
  for (double x : rel_dp3) app(num(x));
  app(num(imu_freq)); app(num(nav_freq)); app(num(out_freq));
  app(numi(preint_frames)); app(num(preint_dt)); app(num(corr_tau));
  app(numi(nav_valid));
  s += invalid_reason.empty() ? "-" : invalid_reason;
  s += ',' + algo_version;
  return s;
}

bool CsvWriter::open(const std::string& path, std::string& err) {
  ofs_ = std::make_unique<std::ofstream>(path);
  if (!*ofs_) { err = "cannot open " + path; ofs_.reset(); return false; }
  ofs_->precision(17);
  return true;
}

void CsvWriter::writeComment(const std::string& line) {
  if (ofs_) *ofs_ << "# " << line << '\n';
}

void CsvWriter::writeHeader() {
  if (ofs_) *ofs_ << CsvRow::header() << '\n';
}

void CsvWriter::writeRow(const CsvRow& row) {
  if (ofs_) *ofs_ << row.toLine() << '\n';
}

}  // namespace mpu
