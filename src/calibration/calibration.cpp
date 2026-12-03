#include "calibration.h"

namespace mpu {

// Build a CalibParams from persisted (QSettings) scalar values. Pure helper so
// the GUI can restore user calibrations without Qt living in this library.
CalibParams calibFromScalars(const std::string& name, double s0, double s1, double s2,
                             double o0, double o1, double o2, bool is_reference_frozen) {
  CalibParams c;
  c.scale = Eigen::Vector3d(s0, s1, s2);
  c.offset = Eigen::Vector3d(o0, o1, o2);
  c.name = name;
  c.is_reference_frozen = is_reference_frozen;
  return c;
}

}  // namespace mpu
