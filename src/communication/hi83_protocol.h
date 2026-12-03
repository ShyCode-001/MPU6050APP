#pragma once
// HiPNUC HI04S2 wire protocol ("HI83"): 921600 8N1, variable-length frames.
//   0..1   sync 0x5A 0xA5
//   2..3   len  u16 LE (payload bytes after the 6-byte header)
//   4..5   crc  u16 LE (poly 0x1021, init 0, MSB-first; over header bytes 0..3 + payload)
//   6..    payload: tag packets, we use tag 0x83 (HI83):
//            tag u8, main_status u16, ins_status u8, data_bitmap u32, then
//            fields in bitmap bit order (bit0 -> bit31):
//              bit0  ACC_B        float32 x3   (m/s^2, body frame)
//              bit1  GYR_B        float32 x3   (deg/s,  body frame)
//              bit2  MAG_B        float32 x3
//              bit3  RPY          float32 x3   (deg)
//              bit4  QUAT         float32 x4   (w x y z)
//              bit5  SYSTEM_TIME  uint64       (microseconds)
//              bit6  UTC          8 bytes      (y m d h min sec_ms u16 rev)
//              bit7  AIR_PRESSURE float32
//              bit8  TEMPERATURE  float32
//              bit9..bit31        see hi83_field_size() (full bitmap table)
// Field sizes/order cross-checked against the HiPNUC SDK decoder
// (hipnuc_dec.c, Apache-2.0). Units verified on-device: |acc| ~ 9.8 while
// static; gyr converted deg/s -> rad/s here; quaternion is wxyz.
#include <cstdint>
#include <cstring>
#include <vector>

namespace hi83 {

constexpr int      PAYLOAD_MAX = 506;  // SDK limit: HIPNUC_MAX_RAW_SIZE(512) - 6
constexpr size_t   HDR_SIZE    = 6;
constexpr uint8_t  SYNC0       = 0x5A;
constexpr uint8_t  SYNC1       = 0xA5;
constexpr uint8_t  TAG_HI83    = 0x83;

inline uint16_t crc16_hipnuc(const uint8_t* data, size_t n, uint16_t init = 0) {
  uint16_t crc = init;
  for (size_t i = 0; i < n; ++i) {
    crc = uint16_t(crc ^ (uint16_t(data[i]) << 8));
    for (int b = 0; b < 8; ++b)
      crc = (crc & 0x8000u) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
  }
  return crc;
}

inline uint16_t le_u16(const uint8_t* p) {
  return uint16_t(p[0]) | uint16_t(uint16_t(p[1]) << 8);
}
inline uint32_t le_u32(const uint8_t* p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
inline uint64_t le_u64(const uint8_t* p) {
  uint64_t lo = le_u32(p), hi = le_u32(p + 4);
  return lo | hi << 32;
}
inline float le_f32(const uint8_t* p) {
  uint32_t u = le_u32(p);
  float f;
  std::memcpy(&f, &u, 4);
  return f;
}

// HI83 bitmap bits (bit index -> field); sizes in bytes, order = bit order.
enum BitmapBit : uint32_t {
  BMAP_ACC_B     = 1u << 0,
  BMAP_GYR_B     = 1u << 1,
  BMAP_MAG_B     = 1u << 2,
  BMAP_RPY       = 1u << 3,
  BMAP_QUAT      = 1u << 4,
  BMAP_SYS_TIME  = 1u << 5,
  BMAP_UTC       = 1u << 6,
  BMAP_AIR_PRESS = 1u << 7,
  BMAP_TEMP      = 1u << 8,
  BMAP_INCLIN    = 1u << 9,
  BMAP_HSS       = 1u << 10,
  BMAP_HSS_FRQ   = 1u << 11,
  BMAP_VEL_ENU   = 1u << 12,
  BMAP_ACC_ENU   = 1u << 13,
  BMAP_INS_LLA   = 1u << 14,
  BMAP_GNSS_QUAL = 1u << 15,
  BMAP_OD_SPEED  = 1u << 16,
  BMAP_UNDULA    = 1u << 17,
  BMAP_DIFF_AGE  = 1u << 18,
  BMAP_NODE_ID   = 1u << 19,
  BMAP_GNSS_LLA  = 1u << 30,
  BMAP_GNSS_VEL  = 1u << 31,
};

// Bytes a bitmap bit occupies inside the HI83 payload (0 = unknown/absent).
inline int hi83_field_size(uint32_t bit) {
  switch (bit) {
    case BMAP_ACC_B: case BMAP_GYR_B: case BMAP_MAG_B:
    case BMAP_RPY: case BMAP_INCLIN: case BMAP_HSS: case BMAP_HSS_FRQ:
    case BMAP_VEL_ENU: case BMAP_ACC_ENU: case BMAP_GNSS_VEL:
      return 12;
    case BMAP_QUAT: return 16;
    case BMAP_SYS_TIME: case BMAP_UTC: return 8;
    case BMAP_AIR_PRESS: case BMAP_TEMP: case BMAP_OD_SPEED:
    case BMAP_UNDULA: case BMAP_DIFF_AGE: case BMAP_GNSS_QUAL:
    case BMAP_NODE_ID: return 4;
    case BMAP_INS_LLA: case BMAP_GNSS_LLA: return 24;
    default: return 0;
  }
}

// Sum of HI83 field sizes selected by the bitmap (header fields excluded).
inline size_t hi83_field_size_bits(uint32_t bitmap) {
  size_t n = 0;
  for (uint32_t bit = 1; bit; bit <<= 1) {
    if (bitmap & bit) n += size_t(hi83_field_size(bit));
  }
  return n;
}

struct Frame {
  uint64_t ts_us = 0;  // sensor system_time_us
  uint16_t seq = 0;    // receiver-side frame counter (HI83 has no wire seq)
  uint16_t flags = 0;  // 0: HI83 carries no firmware fault bits
  float ax = 0, ay = 0, az = 0;          // m/s^2
  float gx = 0, gy = 0, gz = 0;          // rad/s (converted from deg/s)
  float qw = 0, qx = 0, qy = 0, qz = 0;  // wxyz
  bool has_fq = false;
  uint32_t bitmap = 0;
  uint16_t main_status = 0;
  uint8_t  ins_status = 0;
  bool ok = false;
};

constexpr double DEG2RAD = 0.0174532925199433;

// Parse the HI83 payload (p[0] == TAG_HI83, len = payload length).
// Returns ok=false if the tag is not HI83 or the bitmap does not fit.
inline Frame decode_hi83(const uint8_t* p, size_t len) {
  Frame fr;
  if (len < 8 || p[0] != TAG_HI83) return fr;
  fr.main_status = le_u16(p + 1);
  fr.ins_status  = p[3];
  fr.bitmap      = le_u32(p + 4);
  // Strict total-size guard: every selected bitmap field must fit in payload.
  if (8 + hi83_field_size_bits(fr.bitmap) > len) return fr;
  size_t ofs = 8;
  auto take = [&](uint32_t bit, size_t bytes) -> const uint8_t* {
    if (!(fr.bitmap & bit)) return nullptr;
    if (ofs + bytes > len) { fr.ok = false; return nullptr; }  // defensive
    const uint8_t* q = p + ofs;
    ofs += bytes;
    return q;
  };
  if (const uint8_t* q = take(BMAP_ACC_B, 12)) {
    fr.ax = le_f32(q); fr.ay = le_f32(q + 4); fr.az = le_f32(q + 8);
  }
  if (const uint8_t* q = take(BMAP_GYR_B, 12)) {
    fr.gx = le_f32(q) * float(DEG2RAD);
    fr.gy = le_f32(q + 4) * float(DEG2RAD);
    fr.gz = le_f32(q + 8) * float(DEG2RAD);
  }
  if (take(BMAP_MAG_B, 12)) {}        // unused (six-axis)
  if (take(BMAP_RPY, 12)) {}          // unused
  if (const uint8_t* q = take(BMAP_QUAT, 16)) {
    fr.qw = le_f32(q); fr.qx = le_f32(q + 4);
    fr.qy = le_f32(q + 8); fr.qz = le_f32(q + 12);
    fr.has_fq = true;
  }
  if (const uint8_t* q = take(BMAP_SYS_TIME, 8)) {
    fr.ts_us = le_u64(q);
  }
  // Remaining fields are skipped; sizes are fixed by the bitmap table, and the
  // total-size guard above has already validated that they fit.
  fr.ok = true;
  return fr;
}

// Unwraps the sensor u64 microsecond timestamp. HI83 time does not wrap, but a
// real sensor reset shows up as a large backward jump: rebase at 0 and report
// reset=true so the session is invalidated (same contract as the old protocol).
class TsUnwrapper {
 public:
  uint64_t unwrap(uint64_t ts, bool& reset) {
    reset = false;
    if (!have_) { have_ = true; prev_ = ts; return ts; }
    if (ts < prev_) {  // backward jump: true sensor reset
      reset = true;
      have_ = false;
      return ts;
    }
    prev_ = ts;
    return ts;
  }
  void reset() { have_ = false; prev_ = 0; }

 private:
  bool have_ = false;
  uint64_t prev_ = 0;
};

// Variable-length frame assembler: scans for 0x5A 0xA5, reads the length,
// waits for the full frame, validates CRC, then decodes the HI83 payload.
// On any failure it resynchronizes byte-by-byte (handles half/sticky packets).
class FrameAssembler {
 public:
  void feed(const uint8_t* data, size_t n, std::vector<Frame>& out) {
    buf_.insert(buf_.end(), data, data + n);
    size_t pos = 0;
    while (true) {
      while (pos + 1 < buf_.size() && !(buf_[pos] == SYNC0 && buf_[pos + 1] == SYNC1)) ++pos;
      if (pos + 1 >= buf_.size()) {
        // keep a trailing lone SYNC0 for the next chunk
        if (!(buf_.size() >= 1 && buf_.back() == SYNC0 && pos == buf_.size() - 1)) pos = buf_.size();
        trim(pos);
        return;
      }
      if (buf_.size() - pos < HDR_SIZE) { trim(pos); return; }  // half header: wait
      const size_t plen = le_u16(&buf_[pos + 2]);
      if (plen == 0 || plen > PAYLOAD_MAX) { ++pos; continue; }  // bad length: resync
      const size_t total = HDR_SIZE + plen;
      if (buf_.size() - pos < total) { trim(pos); return; }      // half payload: wait
      const uint8_t* f = &buf_[pos];
      const uint16_t crc_expect = le_u16(f + 4);
      uint16_t crc = crc16_hipnuc(f, 4);
      crc = crc16_hipnuc(f + HDR_SIZE, plen, crc);
      if (crc != crc_expect) { ++pos; continue; }                // bad CRC: resync
      Frame fr = decode_hi83(f + HDR_SIZE, plen);
      if (!fr.ok) { ++pos; continue; }
      fr.seq = ++seq_;
      out.push_back(fr);
      pos += total;
    }
  }
  void clear() { buf_.clear(); seq_ = 0; }

 private:
  void trim(size_t pos) { buf_.erase(buf_.begin(), buf_.begin() + long(pos)); }
  std::vector<uint8_t> buf_;
  uint16_t seq_ = 0;
};

}  // namespace hi83
