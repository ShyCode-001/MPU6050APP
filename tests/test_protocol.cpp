// HI83 (HiPNUC HI04S2) protocol unit tests: CRC vector, HI83 decode + unit
// conversion, bitmap variants, half/sticky/garbage resync, length guard,
// timestamp-reset detection.
#include "communication/hi83_protocol.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace hi83;
static int failures = 0;
#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);            \
      failures++;                                                            \
    }                                                                        \
  } while (0)

static void put_le16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void put_le32(uint8_t* p, uint32_t v) {
  p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
}
static void put_le64(uint8_t* p, uint64_t v) {
  put_le32(p, uint32_t(v));
  put_le32(p + 4, uint32_t(v >> 32));
}
static void put_f32(uint8_t* p, float f) {
  uint32_t u;
  std::memcpy(&u, &f, 4);
  put_le32(p, u);
}

// Total wire size of a frame with the given bitmap (header + HI83 payload).
static size_t total_frame_size(uint32_t bitmap) { return HDR_SIZE + 8 + hi83_field_size_bits(bitmap); }

// Build one complete HI83 wire frame. bitmap selects fields; values are the
// same for every field so the unit tests can check any bit combination.
static size_t buildFrame(std::vector<uint8_t>& out, uint32_t bitmap, uint64_t ts_us,
                         float ax, float gx_deg, float qw) {
  const size_t plen = 8 + hi83_field_size_bits(bitmap);
  out.clear();
  out.resize(HDR_SIZE + plen);
  uint8_t* f = out.data();
  f[0] = SYNC0; f[1] = SYNC1;
  put_le16(f + 2, uint16_t(plen));
  uint8_t* p = f + HDR_SIZE;
  p[0] = TAG_HI83;
  put_le16(p + 1, 0x0001);  // main_status
  p[3] = 0x02;              // ins_status
  put_le32(p + 4, bitmap);
  size_t ofs = 8;
  auto emit = [&](uint32_t bit, size_t bytes) {
    if (!(bitmap & bit)) return;
    for (size_t i = 0; i < bytes; i += 4) put_f32(p + ofs + i, 1.0f);
    if (bit == BMAP_QUAT) { put_f32(p + ofs, qw); }
    ofs += bytes;
  };
  emit(BMAP_ACC_B, 12);
  if (bitmap & BMAP_ACC_B) { put_f32(p + ofs - 12, ax); put_f32(p + ofs - 4, 9.8f); }
  emit(BMAP_GYR_B, 12);
  if (bitmap & BMAP_GYR_B) { put_f32(p + ofs - 12, gx_deg); }
  emit(BMAP_MAG_B, 12);
  emit(BMAP_RPY, 12);
  emit(BMAP_QUAT, 16);
  if (bitmap & BMAP_SYS_TIME) { put_le64(p + ofs, ts_us); ofs += 8; }
  // other fields (UTC etc.) left zero-filled; sizes fixed by the table
  uint16_t crc = crc16_hipnuc(f, 4);
  crc = crc16_hipnuc(f + HDR_SIZE, plen, crc);
  put_le16(f + 4, crc);
  return total_frame_size(bitmap);
}

int main() {
  // 1) CRC16 check value: poly 0x1021, init 0, MSB-first over "123456789"
  //    (XMODEM parametrization, matching the HiPNUC SDK's init-0 CRC) -> 0x31C3
  CHECK(crc16_hipnuc(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x31C3);

  // 2) HI83 decode round trip, bitmap = ACC|GYR|TIME|QUAT
  const uint32_t bm = BMAP_ACC_B | BMAP_GYR_B | BMAP_QUAT | BMAP_SYS_TIME;
  std::vector<uint8_t> f;
  buildFrame(f, bm, 1000000ull, -3.25f, 100.0f, 0.707f);
  Frame fr = decode_hi83(f.data() + HDR_SIZE, f.size() - HDR_SIZE);
  CHECK(fr.ok);
  CHECK(fr.bitmap == bm);
  CHECK(std::abs(fr.ax - -3.25f) < 1e-6);
  CHECK(std::abs(fr.az - 9.8f) < 1e-6);
  CHECK(std::abs(fr.gx - 100.0f * float(DEG2RAD)) < 1e-6);  // deg/s -> rad/s
  CHECK(std::abs(fr.qw - 0.707f) < 1e-6);
  CHECK(fr.has_fq);
  CHECK(fr.ts_us == 1000000ull);
  CHECK(fr.main_status == 0x0001);
  CHECK(fr.ins_status == 0x02);

  // 3) Assembler: single frame via feed()
  {
    FrameAssembler asm1;
    std::vector<Frame> out;
    asm1.feed(f.data(), f.size(), out);
    CHECK(out.size() == 1);
    CHECK(out[0].ok);
    CHECK(out[0].ts_us == 1000000ull);
  }

  // 4) Half packet: fed one byte at a time; sticky: two frames glued
  {
    std::vector<uint8_t> f2;
    buildFrame(f2, bm, 2000000ull, 1.0f, 10.0f, 1.0f);
    std::vector<uint8_t> stream(f);
    stream.insert(stream.end(), f2.begin(), f2.end());
    FrameAssembler asm2;
    std::vector<Frame> out;
    for (uint8_t b : stream) asm2.feed(&b, 1, out);  // byte-wise (half packets)
    CHECK(out.size() == 2);
    CHECK(out[0].ts_us == 1000000ull);
    CHECK(out[1].ts_us == 2000000ull);
    std::vector<Frame> out2;
    FrameAssembler asm3;
    asm3.feed(stream.data(), stream.size(), out2);   // sticky
    CHECK(out2.size() == 2);
  }

  // 5) Garbage before frames + corrupted sync bytes: byte-wise resync
  {
    std::vector<uint8_t> stream{0x00, 0xFF, 0x5A, 0x5A, 0xA5, 0x00};
    stream.insert(stream.end(), f.begin(), f.end());
    FrameAssembler asm4;
    std::vector<Frame> out;
    asm4.feed(stream.data(), stream.size(), out);
    CHECK(out.size() == 1);
    CHECK(out[0].ts_us == 1000000ull);
  }

  // 6) Corrupted CRC is rejected (frame must not decode)
  {
    std::vector<uint8_t> bad(f);
    bad[HDR_SIZE + 2] ^= 0xFF;  // flip a payload byte
    FrameAssembler asm5;
    std::vector<Frame> out;
    asm5.feed(bad.data(), bad.size(), out);
    CHECK(out.empty());
  }

  // 7) Bad length field (0 or oversize) forces resync, no crash
  {
    std::vector<uint8_t> bad(f);
    put_le16(bad.data() + 2, 60000);
    FrameAssembler asm6;
    std::vector<Frame> out;
    asm6.feed(bad.data(), bad.size(), out);
    CHECK(out.empty());
    std::vector<uint8_t> bad2(f);
    put_le16(bad2.data() + 2, 0);
    std::vector<Frame> out2;
    asm6.feed(bad2.data(), bad2.size(), out2);
    CHECK(out2.empty());
  }

  // 8) Bitmap without QUAT/SYS_TIME (raw six-axis minimum config)
  {
    const uint32_t bm2 = BMAP_ACC_B | BMAP_GYR_B;
    std::vector<uint8_t> f3;
    buildFrame(f3, bm2, 0, 2.0f, 50.0f, 0);
    Frame fr2 = decode_hi83(f3.data() + HDR_SIZE, f3.size() - HDR_SIZE);
    CHECK(fr2.ok);
    CHECK(!fr2.has_fq);
    CHECK(fr2.ts_us == 0);
    CHECK(std::abs(fr2.ax - 2.0f) < 1e-6);
    CHECK(std::abs(fr2.gx - 50.0f * float(DEG2RAD)) < 1e-6);  // frame builder sets gx only
  }

  // 9) Bitmap with trailing UTC/temperature fields: sizes from the table keep
  //    the total guard exact, fields before them still decode
  {
    const uint32_t bm3 = BMAP_ACC_B | BMAP_SYS_TIME | BMAP_UTC | BMAP_TEMP;
    std::vector<uint8_t> f4;
    buildFrame(f4, bm3, 3000000ull, 0.5f, 0, 0);
    CHECK(f4.size() == HDR_SIZE + 8 + 12 + 8 + 8 + 4);
    Frame fr3 = decode_hi83(f4.data() + HDR_SIZE, f4.size() - HDR_SIZE);
    CHECK(fr3.ok);
    CHECK(fr3.ts_us == 3000000ull);
  }

  // 10) Timestamp reset: backward jump reports reset and rebases
  {
    TsUnwrapper uw;
    bool reset = false;
    CHECK(uw.unwrap(1000, reset) == 1000 && !reset);
    CHECK(uw.unwrap(2000, reset) == 2000 && !reset);
    const uint64_t t = uw.unwrap(5, reset);
    CHECK(reset);
    CHECK(t == 5);
    CHECK(uw.unwrap(6, reset) == 6 && !reset);
  }

  // 11) HI91 (factory-default package): fixed 76B payload, acc in g -> m/s^2,
  //     gyr deg/s -> rad/s, quat wxyz, u32 ms timestamp + rollover unwrap
  {
    std::vector<uint8_t> f5;
    f5.resize(HDR_SIZE + 76);
    f5[0] = SYNC0;                  // sync word (header)
    f5[1] = SYNC1;
    put_le16(f5.data() + 2, 76);    // length field (header)
    uint8_t* p = f5.data() + HDR_SIZE;
    p[0] = TAG_HI91;
    put_le16(p + 1, 0x1800);        // status
    p[3] = 31;                      // temp
    put_f32(p + 4, 0.0f);           // air_pressure
    put_le32(p + 8, 12345);         // system_time ms
    put_f32(p + 12, 0.0f); put_f32(p + 16, 0.0f); put_f32(p + 20, 1.0f);   // acc (g)
    put_f32(p + 24, 10.0f); put_f32(p + 28, 0.0f); put_f32(p + 32, 0.0f);  // gyr (deg/s)
    // mag (p+36..47), rpy (p+48..59) left zero
    put_f32(p + 60, 1.0f); put_f32(p + 64, 0.0f); put_f32(p + 68, 0.0f); put_f32(p + 72, 0.0f);
    uint16_t crc = crc16_hipnuc(f5.data(), 4);
    crc = crc16_hipnuc(p, 76, crc);
    put_le16(f5.data() + 4, crc);

    Frame fr4 = decode_hi91(p, 76);
    CHECK(fr4.ok);
    CHECK(fr4.time_ms);
    CHECK(fr4.ts_ms32 == 12345);
    CHECK(std::abs(fr4.az - float(G_STD)) < 1e-3);              // 1 g -> 9.80665
    CHECK(std::abs(fr4.gx - 10.0f * float(DEG2RAD)) < 1e-6);    // deg/s -> rad/s
    CHECK(fr4.has_fq);
    CHECK(std::abs(fr4.qw - 1.0f) < 1e-6);
    CHECK(fr4.main_status == 0x1800);

    // assembler accepts the HI91 frame
    FrameAssembler asm7;
    std::vector<Frame> out;
    asm7.feed(f5.data(), f5.size(), out);
    CHECK(out.size() == 1);
    CHECK(out[0].ok);

    // HI91 frame is rejected by the HI83 decoder and vice versa
    CHECK(!decode_hi83(p, 76).ok);

    // ms rollover unwrap: forward wrap extends base, backward jump = reset
    TsUnwrap32 uw32;
    bool reset = false;
    CHECK(uw32.unwrap(0xFFFFFFFCu, reset) == 0xFFFFFFFCull && !reset);
    CHECK(uw32.unwrap(4, reset) == (1ull << 32) + 4 && !reset);  // u32 wrapped
    CHECK(uw32.unwrap(0, reset) == 0ull && reset);               // true reset
  }

  if (failures == 0) std::printf("test_protocol: ALL PASSED\n");
  return failures == 0 ? 0 : 1;
}
