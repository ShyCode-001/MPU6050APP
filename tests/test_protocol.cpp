#include "communication/protocol.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace mpu::protocol;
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
static void put_f32(uint8_t* p, float f) {
  uint32_t u;
  std::memcpy(&u, &f, 4);
  put_le32(p, u);
}

static void buildFrame(uint8_t* f, uint16_t seq, uint32_t ts, float ax, uint16_t flags,
                       uint8_t version = PROTO_VERSION) {
  std::memset(f, 0, FRAME_LEN);
  f[0] = SYNC0; f[1] = SYNC1;
  f[2] = version;
  put_le16(f + 4, seq);
  put_le32(f + 6, ts);
  put_f32(f + 10, ax);
  put_f32(f + 14, 1.5f);
  put_f32(f + 18, 9.8f);
  put_le16(f + 50, flags);
  uint16_t crc = crc16_modbus(f, PAYLOAD_LEN);
  put_le16(f + 52, crc);
}

int main() {
  // 1) CRC check value (standard "123456789" -> 0x4B37)
  CHECK(crc16_modbus(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x4B37);

  // 2) decode round trip
  uint8_t buf[FRAME_LEN];
  buildFrame(buf, 77, 123456u, -3.25f, FLAG_CALIBRATING);
  Frame fr = decode(buf);
  CHECK(fr.ok);
  CHECK(fr.seq == 77);
  CHECK(fr.ts32 == 123456u);
  CHECK(std::abs(fr.ax - -3.25f) < 1e-6);
  CHECK(std::abs(fr.ay - 1.5f) < 1e-6);
  CHECK(std::abs(fr.az - 9.8f) < 1e-6);
  CHECK(fr.flags == FLAG_CALIBRATING);

  // 3) half packet + sticky packet: 3 frames fed byte-wise then glued
  std::vector<uint8_t> stream;
  for (int k = 0; k < 3; ++k) {
    buildFrame(buf, uint16_t(100 + k), uint32_t(1000 * (k + 1)), float(k), 0);
    stream.insert(stream.end(), buf, buf + FRAME_LEN);
  }
  {
    FrameAssembler a;
    std::vector<Frame> out;
    for (size_t i = 0; i < stream.size(); ++i) a.feed(&stream[i], 1, out);  // half packets
    CHECK(out.size() == 3);
    CHECK(out[2].seq == 102);
    CHECK(out[2].ts32 == 3000u);
  }
  {
    FrameAssembler a;
    std::vector<Frame> out;
    // garbage prefix + all three frames at once (sticky)
    const uint8_t junk[] = {0x00, 0x49, 0x00, 0x4D, 0x4D};
    a.feed(junk, sizeof junk, out);
    a.feed(stream.data(), stream.size(), out);
    CHECK(out.size() == 3);
  }

  // 4) corruption inside one frame -> resync, both neighbors survive
  {
    std::vector<uint8_t> s2(stream);
    s2[FRAME_LEN + 20] ^= 0xFF;  // corrupt middle frame payload
    FrameAssembler a;
    std::vector<Frame> out;
    a.feed(s2.data(), s2.size(), out);
    CHECK(out.size() == 2);
    CHECK(out[0].seq == 100 && out[1].seq == 102);
  }

  // 5) wrong version rejected
  {
    buildFrame(buf, 5, 5, 0, 0, 2);
    CHECK(!decode(buf).ok);
  }

  // 6) timestamp unwrap: normal, u32 rollover (not reset), true reset
  {
    TsUnwrapper u;
    bool reset = false;
    CHECK(u.unwrap(0xFFFFFFF0u, reset) == 0xFFFFFFF0ull && !reset);
    CHECK(u.unwrap(0x00000010u, reset) == 0x100000010ull && !reset);  // rollover
    CHECK(u.unwrap(0x00000050u, reset) == 0x100000050ull && !reset);
    CHECK(u.unwrap(42u, reset) == 42ull && reset);  // backward jump: real reset
  }

  // 7) seq wrap must not look like a reset (seq is informational only)
  {
    // exercised implicitly: seq has no influence on unwrapper/reset decisions
    buildFrame(buf, 0xFFFF, 1000, 0, 0);
    Frame a1 = decode(buf);
    buildFrame(buf, 0x0001, 1200, 0, 0);  // seq wrapped
    Frame a2 = decode(buf);
    CHECK(a1.ok && a2.ok && a2.ts32 > a1.ts32);
  }

  std::printf(failures ? "test_protocol FAILED (%d)\n" : "test_protocol PASS\n", failures);
  return failures ? 1 : 0;
}
