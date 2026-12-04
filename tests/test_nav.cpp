#include "core/nav_core.h"

#include <cstdio>
#include <string>
#include <vector>

#include "io/csv_io.h"

using namespace mpu;
static int failures = 0;
#define CHECK(cond)                                                       \
  do {                                                                    \
    if (!(cond)) {                                                        \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
      failures++;                                                         \
    }                                                                     \
  } while (0)

static std::vector<Output> runRange(const std::vector<RawSample>& data, size_t begin,
                                    size_t end, Config cfg) {
  Navigator nav(cfg);
  std::vector<Output> outs;
  for (size_t i = begin; i < end && i < data.size(); ++i) {
    Sample s;
    s.ts = data[i].ts_us;
    s.a = Eigen::Vector3d(data[i].ax, data[i].ay, data[i].az);
    s.w = Eigen::Vector3d(data[i].gx, data[i].gy, data[i].gz);
    outs.push_back(nav.push(s));
  }
  return outs;
}

int main(int argc, char** argv) {
  const char* csv = argc > 1 ? argv[1] : "../reference/imu_20261203_111126.csv";
  std::vector<RawSample> data;
  std::string err;
  if (!loadRawCsv(csv, data, err)) {
    std::printf("cannot load %s: %s\n", csv, err.c_str());
    return 2;
  }
  std::printf("loaded %zu frames\n", data.size());

  Config cfg = Config::rectangleReference();
  cfg.enableAhrsFeedback = false;  // V2 baseline: keep reference numerics identical

  // 1) full run
  const std::vector<Output> full = runRange(data, 0, data.size(), cfg);
  CHECK(full.size() == data.size());
  const Output& last = full.back();
  std::printf("end p = %.8f %.8f %.8f  counts %d/%d/%d  reject %d/%d/%d\n", last.p.x(),
              last.p.y(), last.p.z(), last.accepted[0], last.accepted[1], last.accepted[2],
              last.rejected[0], last.rejected[1], last.rejected[2]);
  // reference baseline from DEVELOPMENT.md
  CHECK(std::abs(last.p.x() - 0.01226222) < 5e-8);
  CHECK(std::abs(last.p.y() - -0.04534834) < 5e-8);
  CHECK(std::abs(last.p.z() - 0.13848622) < 5e-8);
  CHECK(last.accepted[0] == 451 && last.accepted[1] == 86 && last.accepted[2] == 87);
  CHECK(last.rejected[0] == 0 && last.rejected[1] == 1 && last.rejected[2] == 0);

  // 2) prefix causality: first 5000 frames alone == first 5000 outputs of full run
  const size_t K = std::min<size_t>(5000, data.size());
  const std::vector<Output> pre = runRange(data, 0, K, cfg);
  CHECK(pre.size() == K);
  double maxdiff = 0;
  for (size_t i = 0; i < K; ++i) {
    CHECK(pre[i].initialized == full[i].initialized);
    CHECK(pre[i].stationary == full[i].stationary);
    for (int j = 0; j < 3; ++j) {
      maxdiff = std::max(maxdiff, std::abs(pre[i].p[j] - full[i].p[j]));
      maxdiff = std::max(maxdiff, std::abs(pre[i].v[j] - full[i].v[j]));
    }
  }
  std::printf("prefix causality max |dp|+|dv| = %.3e\n", maxdiff);
  CHECK(maxdiff == 0.0);

  // 3) duplicate / out-of-order samples are never integrated twice
  {
    Navigator nav(cfg);
    Sample s;
    s.ts = data[2000].ts_us;
    s.a = Eigen::Vector3d(data[2000].ax, data[2000].ay, data[2000].az);
    s.w = Eigen::Vector3d(data[2000].gx, data[2000].gy, data[2000].gz);
    const Output a = nav.push(s);
    const Output b = nav.push(s);  // duplicate ts -> no integration
    CHECK(a.t == b.t && a.p == b.p && a.v == b.v);
  }

  // 4) nonfinite sample invalidates the session; it stays invalid until reset
  {
    Navigator nav(cfg);
    for (size_t i = 0; i < 3000; ++i) {
      Sample s;
      s.ts = data[i].ts_us;
      s.a = Eigen::Vector3d(data[i].ax, data[i].ay, data[i].az);
      s.w = Eigen::Vector3d(data[i].gx, data[i].gy, data[i].gz);
      nav.push(s);
    }
    Output ok = nav.push(Sample{});  // fresh zero sample at ts=0 -> rejected (ts <= lastTs)
    (void)ok;
    Sample bad;
    bad.ts = data[3000].ts_us + 2000;
    bad.a = Eigen::Vector3d(std::nan(""), 0, 9.8);
    bad.w = Eigen::Vector3d(0, 0, 0);
    const Output o1 = nav.push(bad);
    CHECK(!o1.valid);
    Sample next;
    next.ts = bad.ts + 2000;
    next.a = Eigen::Vector3d(0.2, 0.1, 9.85);
    next.w = Eigen::Vector3d(0, 0, 0);
    const Output o2 = nav.push(next);
    CHECK(!o2.valid);          // invalid persists
    CHECK(o2.t == o1.t);       // no integration after invalidation
    CHECK(nav.isInvalid());
    nav.reset();
    CHECK(!nav.isInvalid());
  }

  // 5) big gap invalidates (maxDt)
  {
    Navigator nav(cfg);
    uint64_t ts = 1000000ull;
    Sample s;
    s.ts = ts;
    s.a = Eigen::Vector3d(0, 0, 9.81);
    s.w.setZero();
    for (int i = 0; i < 600; ++i) {  // 1.2 s at 2 ms, enough to pass init window
      s.ts = ts + uint64_t(i) * 2000ull;
      s.a.z() = 9.81;
      nav.push(s);
    }
    const Output pre_gap = nav.push(s);
    Sample gapped;
    gapped.ts = s.ts + 300000ull;  // 0.3 s gap > maxDt 0.1
    gapped.a = Eigen::Vector3d(0, 0, 9.81);
    gapped.w.setZero();
    const Output o = nav.push(gapped);
    CHECK(nav.isInvalid());
    CHECK(!o.valid);
    (void)pre_gap;
  }

  // 6) V2 AHRS feedback: on/off switch changes the trajectory, each variant is
  //    deterministic and causally consistent; off == the reference baselines above.
  {
    const std::vector<Output> on1 = runRange(data, 0, data.size(), Config::rectangleReference());
    const std::vector<Output> on2 = runRange(data, 0, data.size(), Config::rectangleReference());
    const Output& lastOn = on1.back();
    std::printf("AHRS-on end p = %.8f %.8f %.8f  counts %d/%d/%d\n", lastOn.p.x(), lastOn.p.y(),
                lastOn.p.z(), lastOn.accepted[0], lastOn.accepted[1], lastOn.accepted[2]);
    // deterministic
    CHECK(lastOn.p == on2.back().p && lastOn.v == on2.back().v);
    // the feedback must actually act on this moving dataset
    long long accepted = 0;
    double maxAbsFb = 0;
    for (const auto& o : on1) {
      if (o.ahrsAccepted) {
        accepted++;
        maxAbsFb = std::max(maxAbsFb, o.ahrsFeedback.cwiseAbs().maxCoeff());
      }
    }
    std::printf("AHRS-on accepted frames=%lld max|feedback|=%.4f rad/s\n", accepted, maxAbsFb);
    CHECK(accepted > 0);
    CHECK(maxAbsFb > 0.0);
    // diagnostics are consistent: feedback nonzero only when accepted
    for (const auto& o : on1) {
      CHECK(o.ahrsAccepted == (o.ahrsFeedback.array().abs().maxCoeff() > 0.0));
      if (o.ahrsAccepted) CHECK(o.ahrsAngleDeg <= 10.0 + 1e-9);
    }
    // prefix causality of the AHRS-on run
    const std::vector<Output> onPre = runRange(data, 0, K, Config::rectangleReference());
    double diffOn = 0;
    for (size_t i = 0; i < K; ++i) {
      for (int j = 0; j < 3; ++j) {
        diffOn = std::max(diffOn, std::abs(onPre[i].p[j] - on1[i].p[j]));
        diffOn = std::max(diffOn, std::abs(onPre[i].v[j] - on1[i].v[j]));
      }
    }
    std::printf("AHRS-on prefix causality max |dp|+|dv| = %.3e\n", diffOn);
    CHECK(diffOn == 0.0);
    // covariance diagonal logging is live (the V2 CSV fix)
    bool pdiagLive = false;
    for (const auto& o : on1)
      if (o.initialized && o.pdiag[8] > 0.0) { pdiagLive = true; break; }
    CHECK(pdiagLive);
    // on differs from off on this dataset (sanity that the switch is wired)
    double diffOff = 0;
    for (size_t i = 0; i < full.size(); ++i)
      for (int j = 0; j < 3; ++j) diffOff = std::max(diffOff, std::abs(full[i].v[j] - on1[i].v[j]));
    std::printf("AHRS on-vs-off max |dv| = %.4f m/s\n", diffOff);
    CHECK(diffOff > 1e-6);
  }

  std::printf(failures ? "test_nav FAILED (%d)\n" : "test_nav PASS\n", failures);
  return failures ? 1 : 0;
}
