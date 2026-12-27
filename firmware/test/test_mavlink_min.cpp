// Host test: g++ -std=c++17 -I../drone_scanner test_mavlink_min.cpp -o t && python3 make_frames.py | ./t
#include <cassert>
#include <cmath>
#include <cstdio>
#include "mavlink_min.h"
int main() {
  mav::Parser p; int n[200] = {0}, c; float yaw = 0, y = 0; uint16_t ch6 = 0, cm = 0; bool armed = false;
  while ((c = getchar()) != EOF)
    if (p.feed((uint8_t)c)) {
      const uint8_t* d = p.frame.payload; n[p.frame.id]++;
      if (p.frame.id == 30) yaw = mav::f32(d + 12);
      if (p.frame.id == 32) y = mav::f32(d + 8);
      if (p.frame.id == 65) ch6 = mav::u16(d + 14);
      if (p.frame.id == 132) cm = mav::u16(d + 8);
      if (p.frame.id == 0) armed = d[6] & 0x80;
      if (p.frame.id == 76) { assert(mav::f32(d) == 32.0f); assert(fabs(mav::f32(d + 4) - 40000.0f) < 1); assert(mav::u16(d + 28) == 511); }
    }
  assert(n[0] == 1 && n[30] == 1 && n[32] == 2 && n[65] == 1 && n[132] == 1);
  assert(p.bad == 1);                                            // the corrupted ATTITUDE frame was rejected
  assert(fabs(yaw - 1.25f) < 1e-6 && y == 0.0f && ch6 == 1900 && cm == 123 && armed);
  // our COMMAND_LONG must survive our own parser, and pymavlink checks it in make_frames.py --check
  uint8_t b[64]; uint8_t len = mav::setMessageInterval(b, 7, 1, 32, 25.0f); bool got = false;
  for (int i = 0; i < len; i++) got |= p.feed(b[i]);
  assert(got && p.frame.id == 76 && mav::u16(p.frame.payload + 28) == 511);
  FILE* f = fopen("cmd.bin", "wb"); fwrite(b, 1, len, f); fclose(f);
  // interpolation, including the +/-180 deg seam
  mav::History<8> h; float a[6] = {0, 0, 3.10f, 0, 0, 0}, e[6] = {0, 0, -3.10f, 0, 0, 0}, o[6];
  h.push(1000, a); h.push(1040, e);
  assert(h.at(1020, o, 0, 3) == 20 && fabs(fabs(o[2]) - 3.14159f) < 0.01);
  assert(h.at(990, o, 0, 3) == 10 && fabs(o[2] - 3.10f) < 1e-6);
  mav::History<8> none; assert(none.at(5, o, 0, 3) == -1);
  mav::ClockSync k; assert(k.toLocal(100, 5000) == 5000); assert(k.toLocal(140, 5100) == 5040); assert(k.toLocal(180, 5075) == 5075);
  puts("mavlink_min: all checks passed");
}
