#pragma once
// Firmware wire protocol: 500 Hz, 921600 8N1, 54-byte little-endian frames.
//   0..1   sync 0x49 0x4D ("IM")
//   2      protocol version (1)
//   3      reserved
//   4..5   seq  u16 LE
//   6..9   ts   u32 LE (microseconds, wraps; unwrapped by TsUnwrapper)
//   10..21 ax ay az float32 LE (m/s^2)
//   22..33 gx gy gz float32 LE (rad/s)
//   34..49 qw qx qy qz float32 LE (firmware attitude, reference only)
//   50..51 flags u16 LE
//   52..53 CRC16 Modbus (init 0xFFFF, poly 0xA001) over bytes 0..51
// Must be cross-checked against the actual firmware; no command ACKs are guessed here.
#include <cstdint>
#include <cstring>
#include <vector>

namespace mpu {
namespace protocol {

constexpr int      FRAME_LEN     = 54;
constexpr int      PAYLOAD_LEN   = 52;
constexpr uint8_t  SYNC0         = 0x49;
constexpr uint8_t  SYNC1         = 0x4D;
constexpr uint8_t  PROTO_VERSION = 1;

enum FrameFlags : uint16_t {
  FLAG_DT_INVALID  = 1u << 0,
  FLAG_GYRO_SAT    = 1u << 1,
  FLAG_ACC_RANGE   = 1u << 2,
  FLAG_NO_BIAS     = 1u << 3,
  FLAG_ACC_SAT     = 1u << 4,
  FLAG_I2C_ERROR   = 1u << 5,
  FLAG_CALIBRATING = 1u << 6,
};

inline uint16_t crc16_modbus(const uint8_t* data, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b)
      crc = (crc & 1u) ? uint16_t((crc >> 1) ^ 0xA001) : uint16_t(crc >> 1);
  }
  return crc;
}

inline uint16_t le_u16(const uint8_t* p) {
  return uint16_t(p[0]) | uint16_t(uint16_t(p[1]) << 8);
}
inline uint32_t le_u32(const uint8_t* p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
inline float le_f32(const uint8_t* p) {
  uint32_t u = le_u32(p);
  float f;
  std::memcpy(&f, &u, 4);
  return f;
}

struct Frame {
  uint16_t seq = 0;
  uint32_t ts32 = 0;      // raw MCU u32 timestamp
  uint64_t ts_us = 0;     // unwrapped monotonic timestamp
  bool ts_reset = false;  // true MCU reset detected (backward jump, not u32 rollover)
  float ax = 0, ay = 0, az = 0;
  float gx = 0, gy = 0, gz = 0;
  float qw = 0, qx = 0, qy = 0, qz = 0;
  uint16_t flags = 0;
  bool ok = false;
};

inline Frame decode(const uint8_t* f) {
  Frame fr;
  if (!(f[0] == SYNC0 && f[1] == SYNC1)) return fr;
  uint16_t crc = le_u16(f + 52);
  if (crc16_modbus(f, PAYLOAD_LEN) != crc) return fr;
  if (f[2] != PROTO_VERSION) return fr;
  fr.seq   = le_u16(f + 4);
  fr.ts32  = le_u32(f + 6);
  fr.ax = le_f32(f + 10); fr.ay = le_f32(f + 14); fr.az = le_f32(f + 18);
  fr.gx = le_f32(f + 22); fr.gy = le_f32(f + 26); fr.gz = le_f32(f + 30);
  fr.qw = le_f32(f + 34); fr.qx = le_f32(f + 38); fr.qy = le_f32(f + 42); fr.qz = le_f32(f + 46);
  fr.flags = le_u16(f + 50);
  fr.ok = true;
  return fr;
}

// Unwraps the MCU u32 microsecond timestamp into a monotonically increasing u64.
// A forward rollover extends the base; a large backward jump is a true MCU reset
// (the unwrapper rebases at 0 and reports reset=true so the session is invalidated).
class TsUnwrapper {
 public:
  uint64_t unwrap(uint32_t ts32, bool& reset) {
    reset = false;
    if (!have_) { have_ = true; prev32_ = ts32; return base_ + ts32; }
    uint32_t fwd = ts32 - prev32_;  // mod 2^32
    if (fwd < 0x80000000u) {        // forward step (normal or u32 rollover)
      if (ts32 < prev32_) base_ += 1ull << 32;
      prev32_ = ts32;
      return base_ + ts32;
    }
    reset = true;                   // backward jump: real reset, rebase
    base_ = 0;
    prev32_ = ts32;
    return ts32;
  }
  void reset() { have_ = false; base_ = 0; }

 private:
  bool have_ = false;
  uint32_t prev32_ = 0;
  uint64_t base_ = 0;
};

// Byte-stream assembler: scans for the sync word, validates CRC + version,
// resynchronizes byte-by-byte on failure, handles half and sticky packets.
class FrameAssembler {
 public:
  void feed(const uint8_t* data, size_t n, std::vector<Frame>& out) {
    buf_.insert(buf_.end(), data, data + n);
    size_t pos = 0;
    while (true) {
      while (pos + 1 < buf_.size() && !(buf_[pos] == SYNC0 && buf_[pos + 1] == SYNC1)) ++pos;
      if (pos + 1 >= buf_.size()) {  // keep a trailing lone SYNC0 for the next chunk
        if (!(buf_.size() >= 1 && buf_.back() == SYNC0 && pos == buf_.size() - 1)) pos = buf_.size();
        trim(pos);
        return;
      }
      if (buf_.size() - pos < FRAME_LEN) { trim(pos); return; }  // half packet: wait
      Frame fr = decode(&buf_[pos]);
      if (fr.ok) {
        out.push_back(fr);
        pos += FRAME_LEN;
      } else {
        ++pos;  // resync one byte
      }
    }
  }
  void clear() { buf_.clear(); }

 private:
  void trim(size_t pos) { buf_.erase(buf_.begin(), buf_.begin() + long(pos)); }
  std::vector<uint8_t> buf_;
};

}  // namespace protocol
}  // namespace mpu
