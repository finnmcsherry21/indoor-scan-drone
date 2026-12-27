// Minimal MAVLink v2 receive/send for the scanner. No Arduino dependencies, so firmware/test/ can compile it on a PC.
#pragma once
#include <stdint.h>
#include <string.h>

namespace mav {

struct MsgInfo { uint32_t id; uint8_t crcExtra; uint8_t len; };
// crc_extra and full payload length from the MAVLink common dialect
static const MsgInfo kMsgs[] = {
  {0, 50, 9}, {30, 39, 28}, {32, 185, 28}, {65, 118, 42}, {132, 85, 39}, {76, 152, 33},
};
inline const MsgInfo* info(uint32_t id) {
  for (const MsgInfo& m : kMsgs) if (m.id == id) return &m;
  return nullptr;
}

inline uint16_t crcAdd(uint16_t crc, uint8_t b) {          // CRC-16/MCRF4XX
  uint8_t t = b ^ (uint8_t)(crc & 0xFF);
  t ^= (uint8_t)(t << 4);
  return (crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4);
}

inline float    f32(const uint8_t* p) { float v; memcpy(&v, p, 4); return v; }
inline uint32_t u32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }
inline uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

struct Frame { uint32_t id; uint8_t sysid, compid, len; uint8_t payload[256]; };

// Byte-wise parser. feed() returns true when a frame with a valid checksum is in `frame`.
// MAVLink v2 cuts trailing zero bytes, so the payload is zero-filled to its full length.
class Parser {
 public:
  Frame frame;
  uint32_t good = 0, bad = 0;
  bool feed(uint8_t c) {
    if (n_ == 0 && c != 0xFD) return false;
    buf_[n_++] = c;
    if (n_ < 10) return false;
    const uint16_t total = 12 + buf_[1] + ((buf_[2] & 0x01) ? 13 : 0);   // signed frames carry 13 more bytes
    if (n_ < total) return false;
    n_ = 0;
    const uint8_t len = buf_[1];
    const uint32_t id = buf_[7] | ((uint32_t)buf_[8] << 8) | ((uint32_t)buf_[9] << 16);
    const MsgInfo* m = info(id);
    if (!m) return false;                                               // a message this firmware does not use
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 1; i < 10 + len; i++) crc = crcAdd(crc, buf_[i]);
    crc = crcAdd(crc, m->crcExtra);
    if (crc != u16(buf_ + 10 + len)) { bad++; return false; }
    good++;
    frame.id = id; frame.sysid = buf_[5]; frame.compid = buf_[6]; frame.len = m->len;
    memset(frame.payload, 0, sizeof(frame.payload));
    memcpy(frame.payload, buf_ + 10, len);
    return true;
  }
 private:
  uint8_t buf_[300];
  uint16_t n_ = 0;
};

// COMMAND_LONG / MAV_CMD_SET_MESSAGE_INTERVAL. ArduPilot numbers its SRx_ stream parameters by MAVLink channel, not by
// UART, so asking for the messages from here works whatever port the board is on. Returns the frame length.
inline uint8_t setMessageInterval(uint8_t* out, uint8_t seq, uint8_t targetSys, uint32_t msgId, float hz) {
  uint8_t p[33]; memset(p, 0, sizeof(p));
  const float a = (float)msgId, us = 1e6f / hz;
  memcpy(p + 0, &a, 4); memcpy(p + 4, &us, 4);
  const uint16_t cmd = 511; memcpy(p + 28, &cmd, 2);
  p[30] = targetSys; p[31] = 1; p[32] = 0;
  uint8_t len = sizeof(p);
  while (len > 1 && p[len - 1] == 0) len--;
  out[0] = 0xFD; out[1] = len; out[2] = 0; out[3] = 0; out[4] = seq; out[5] = targetSys; out[6] = 191;   // onboard computer
  out[7] = 76; out[8] = 0; out[9] = 0;
  memcpy(out + 10, p, len);
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 1; i < 10 + len; i++) crc = crcAdd(crc, out[i]);
  crc = crcAdd(crc, 152);
  out[10 + len] = crc & 0xFF; out[11 + len] = crc >> 8;
  return 12 + len;
}

// ---- Pose history and interpolation ----
struct Pose { float x, y, z, roll, pitch, yaw, vx, vy, vz, wx, wy, wz; };

inline float wrapPi(float a) { while (a > 3.14159265f) a -= 6.2831853f; while (a < -3.14159265f) a += 6.2831853f; return a; }

template <int N> class History {                 // samples of K floats against a local clock in ms
 public:
  void push(uint32_t ms, const float* v) { t_[head_] = ms; memcpy(v_[head_], v, sizeof(v_[0])); head_ = (head_ + 1) % N; if (count_ < N) count_++; }
  // Value at time ms. angleFrom = first index that is an angle in rad. Returns the distance in ms to the nearest sample, -1 if empty.
  int32_t at(uint32_t ms, float* out, int angleFrom, int angleTo) const {
    int lo = -1, hi = -1; int32_t dlo = 0x7FFFFFFF, dhi = 0x7FFFFFFF;
    for (int i = 0; i < count_; i++) {
      int32_t d = (int32_t)(t_[i] - ms);
      if (d <= 0 && -d < dlo) { dlo = -d; lo = i; }
      if (d >= 0 && d < dhi) { dhi = d; hi = i; }
    }
    if (lo < 0 && hi < 0) return -1;
    if (lo < 0 || hi < 0 || lo == hi) { int k = lo < 0 ? hi : lo; memcpy(out, v_[k], sizeof(v_[0])); return lo < 0 ? dhi : dlo; }
    const float f = (float)dlo / (float)(dlo + dhi);
    for (int j = 0; j < 6; j++) {
      float d = v_[hi][j] - v_[lo][j];
      if (j >= angleFrom && j < angleTo) d = wrapPi(d);
      out[j] = v_[lo][j] + f * d;
      if (j >= angleFrom && j < angleTo) out[j] = wrapPi(out[j]);
    }
    return dlo < dhi ? dlo : dhi;
  }
 private:
  uint32_t t_[N] = {0}; float v_[N][6] = {{0}}; int head_ = 0, count_ = 0;
};

// Maps flight-controller boot time to the local clock: keeps the smallest delay seen, so UART queueing does not shift poses.
class ClockSync {
 public:
  uint32_t toLocal(uint32_t fcMs, uint32_t nowMs) {
    const int32_t off = (int32_t)(nowMs - fcMs);
    if (!have_ || off < off_ || off - off_ > 2000) { off_ = off; have_ = true; }
    else if (nowMs - lastSlew_ > 10000) { off_ += 1; lastSlew_ = nowMs; }       // follow crystal drift
    return fcMs + (uint32_t)off_;
  }
 private:
  int32_t off_ = 0; uint32_t lastSlew_ = 0; bool have_ = false;
};

}  // namespace mav
