// Causal CSV replay CLI: same contract as the reference harness
// (tools/replay.cpp): input CSV with ts_us,ax..gz (+ flags, must be 0),
// writes the per-frame 15D estimate stream. Default runs the V2 baseline
// (AHRS feedback off, numerically identical to 15D_ALL_LIVE); pass --ahrs
// as the third argument to enable the V2 AHRS continuous attitude feedback.
#include "core/nav_core.h"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "io/csv_io.h"

int main(int argc, char** argv) {
  if (argc != 3 && !(argc == 4 && std::string(argv[3]) == "--ahrs")) {
    std::cerr << "usage: replay input.csv output.csv [--ahrs]\n";
    return 1;
  }
  const bool ahrs = argc == 4;
  std::vector<mpu::RawSample> data;
  std::string err;
  if (!mpu::loadRawCsv(argv[1], data, err)) {
    std::cerr << err << "\n";
    return 2;
  }
  for (const auto& s : data) {
    if (s.flags != 0) {
      std::cerr << "reference harness expects flags=0\n";
      return 3;
    }
  }
  std::ofstream out(argv[2]);
  if (!out) {
    std::cerr << "cannot open output\n";
    return 2;
  }
  out << std::setprecision(17)
      << "time_s,initialized,stationary,score,px,py,pz,vx,vy,vz,qw,qx,qy,qz,"
         "ba_x,ba_y,ba_z,bg_x,bg_y,bg_z,sigma,valid,zupt_count,zaru_count,gravity_count\n";
  mpu::Config cfg = mpu::Config::rectangleReference();
  cfg.enableAhrsFeedback = ahrs;
  mpu::Navigator nav(cfg);
  mpu::Output o;
  for (const auto& s : data) {
    mpu::Sample x;
    x.ts = s.ts_us;
    x.a = mpu::V3(s.ax, s.ay, s.az);
    x.w = mpu::V3(s.gx, s.gy, s.gz);
    o = nav.push(x);
    out << o.t << ',' << o.initialized << ',' << o.stationary << ',' << o.score;
    for (auto v : {o.p, o.v})
      for (int i = 0; i < 3; ++i) out << ',' << v[i];
    out << ',' << o.q.w() << ',' << o.q.x() << ',' << o.q.y() << ',' << o.q.z();
    for (auto v : {o.ba, o.bg})
      for (int i = 0; i < 3; ++i) out << ',' << v[i];
    out << ',' << o.sigma << ',' << o.valid << ',' << o.accepted[0] << ',' << o.accepted[1]
        << ',' << o.accepted[2] << '\n';
  }
  std::cerr << "end p=" << o.p.transpose()
            << " updates=" << o.accepted[0] << '/' << o.accepted[1] << '/' << o.accepted[2]
            << " reject=" << o.rejected[0] << '/' << o.rejected[1] << '/' << o.rejected[2]
            << '\n';
  return 0;
}
