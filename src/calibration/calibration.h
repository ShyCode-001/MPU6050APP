#pragma once
// Accelerometer calibration. Core convention: a_cal = scale * a_raw + offset
// (mpu::Config::scale / Config::offset). Six-face calibration derives the
// physical model scale_i = 2g/(pos_i - neg_i), off_i = (pos_i + neg_i)/2 and
// converts to the core convention with offset_core = -scale * off.
//
// The frozen rectangle-reference coefficients belong to one specific device
// and recording only; they must be selected explicitly and are never the
// default for a live sensor.
#include <Eigen/Dense>
#include <string>

namespace mpu {

struct CalibParams {
  Eigen::Vector3d scale = Eigen::Vector3d::Ones();
  Eigen::Vector3d offset = Eigen::Vector3d::Zero();  // core convention: a_cal = scale*a_raw + offset
  std::string name = "default";
  bool is_reference_frozen = false;
};

inline CalibParams defaultCalib() { return CalibParams{}; }

// Frozen regression coefficients of the reference rectangle recording.
// NOT a default for new sensors; must be selected explicitly for replay of
// that CSV only.
inline CalibParams rectangleReferenceCalib() {
  CalibParams c;
  c.scale = Eigen::Vector3d(1.00592959, 0.99850965, 0.98512862);
  c.offset = Eigen::Vector3d(-0.28288043, -0.04802748, 0.03373420);
  c.name = "rectangle_reference_frozen";
  c.is_reference_frozen = true;
  return c;
}

struct SixFaceSamples {
  // Mean raw acceleration (m/s^2) of each static face, axis = measurement axis.
  Eigen::Vector3d pos[3];  // +X +Y +Z faces down (axis reads +g)
  Eigen::Vector3d neg[3];  // -X -Y -Z faces down (axis reads -g)
};

// pos[k] / neg[k]: mean of axis k with +k / -k pointing up respectively.
// On failure returns false and fills err.
inline bool computeSixFace(const SixFaceSamples& s, double g, CalibParams& out, std::string& err) {
  Eigen::Vector3d scale, offPhysical;
  for (int i = 0; i < 3; ++i) {
    double p = s.pos[i][i], n = s.neg[i][i];
    if (!(p - n > 1.0)) {
      err = "face span too small on axis " + std::to_string(i) + " (check placement or units)";
      return false;
    }
    scale[i] = 2.0 * g / (p - n);
    offPhysical[i] = (p + n) / 2.0;
  }
  out.scale = scale;
  out.offset = -scale.cwiseProduct(offPhysical);
  out.name = "six_face";
  out.is_reference_frozen = false;
  return true;
}

inline Eigen::Vector3d applyCalib(const CalibParams& c, const Eigen::Vector3d& raw) {
  return c.scale.cwiseProduct(raw) + c.offset;
}

// Build a CalibParams from persisted scalar values (QSettings round trip).
CalibParams calibFromScalars(const std::string& name, double s0, double s1, double s2,
                             double o0, double o1, double o2, bool is_reference_frozen);

}  // namespace mpu
