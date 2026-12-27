// Self-check for decode.h and can_tx.h: one signed SHB CAM frame from a passenger car.
// Build: g++ -std=c++20 decode_test.cpp -o /tmp/t && /tmp/t
#include "can_tx.h"
#include <cassert>
#include <cmath>
#include <cstdio>
using namespace its_g5_decode;
int main() {
  std::vector<uint8_t> f = {0x88, 0x00, 0, 0, 0xff,0xff,0xff,0xff,0xff,0xff, 1,2,3,4,5,6, 0xff,0xff,0xff,0xff,0xff,0xff, 0,0,  // QoS data hdr
                            0x00, 0x00,                                                    // QoS ctrl
                            0xAA,0xAA,0x03,0,0,0,0x89,0x47,                                // SNAP GN
                            0x12, 0x00, 0x1a, 0x01,                                        // basic, NH=2 secured
                            0x03, 0x81, 0x00, 0x40, 0x03, 0x80, 0x30,                      // 1609.2 signedData/unsecuredData len
                            0x20, 0x50, 0x02, 0x80, 0x00, 0x30, 0x01, 0x00};               // common: NH=BTP-B, HT=5 HST=0
  uint8_t pv[24] = {5 << 2, 0, 1,2,3,4,5,6,  0,0,0,0,
                    0x1C,0xB3,0x8A,0x40,   // lat 481528384 -> 48.1528384
                    0x0A,0x34,0x5A,0x60,   // lon 171203168 -> 17.1203168
                    0x05,0x6E,             // 1390 * 0.01 m/s = 50.04 km/h
                    0x04,0xD2};            // 123.4 deg
  f.insert(f.end(), pv, pv + 24);
  uint8_t media[4] = {0}; f.insert(f.end(), media, media + 4);
  uint8_t btp[4] = {0x07, 0xD1, 0, 0}; f.insert(f.end(), btp, btp + 4);  // port 2001
  for (int k = 0; k < 10; k++) f.push_back(0xA0 + k);                     // CAM payload, 10 bytes
  Info i;
  assert(parse(f, i));
  assert(i.secured && i.port == 2001 && i.station_type == 5);
  assert(std::fabs(i.lat - 48.1528384) < 1e-7 && std::fabs(i.lon - 17.1203168) < 1e-7);
  assert(std::fabs(i.speed_kmh - 50.04f) < 0.01f && std::fabs(i.heading - 123.4f) < 0.01f);
  assert(i.addr == 0x1400010203040506ULL);
  assert(handle(f) && stats.cam == 1);
  assert(due(i.addr, 1000, 1000) && !due(i.addr, 1999, 1000) && due(2, 1999, 1000) && due(i.addr, 2000, 1000));
  assert(i.payload == f.size() - 10 && f[i.payload] == 0xA0);

  // CAN: station frames + 11 MSG_HEAD (the 85 bytes before the message) + MSG_START + 2 MSG_DATA (8 + 2 bytes)
  struct Frame { uint32_t id; std::vector<uint8_t> d; };
  std::vector<Frame> bus;
  auto send = [&](uint32_t id, const uint8_t *d, size_t n) { bus.push_back({id, {d, d + n}}); return true; };
  const uint16_t key = its_g5_can::station_key(i.addr);
  assert(i.payload == 85 && its_g5_can::forward(f, i, -71.6f, 10000, send) == 16);
  std::vector<uint8_t> packet;
  for (size_t k = 0; k < 11; k++) {
    assert(bus[2 + k].id == 0x1E120001u + k);
    packet.insert(packet.end(), bus[2 + k].d.begin(), bus[2 + k].d.end());
  }
  bus.erase(bus.begin() + 2, bus.begin() + 13);
  packet.insert(packet.end(), bus[3].d.begin(), bus[3].d.end());
  packet.insert(packet.end(), bus[4].d.begin(), bus[4].d.end());
  assert(packet == f);  // head + message = the packet as heard
  assert(bus[0].id == (0x1E010000u | key) && bus[1].id == (0x1E020000u | key));
  assert(bus[0].d[0] == 0x40 && bus[0].d[3] == 0x1C);              // lat 481528384 LE
  assert(bus[1].d[0] == 0x6E && bus[1].d[1] == 0x05);              // 1390 * 0.01 m/s
  assert(bus[1].d[2] == 0xD2 && bus[1].d[3] == 0x04);              // 1234 * 0.1 deg
  assert(bus[1].d[4] == 5 && bus[1].d[5] == 1 && bus[1].d[6] == 1 && int8_t(bus[1].d[7]) == -72);
  assert(bus[2].id == 0x1E100000u && bus[2].d[4] == 10 && bus[2].d[2] == 0xD1 && bus[2].d[3] == 0x07);
  assert(bus[3].id == 0x1E110001u && bus[3].d.size() == 8 && bus[3].d[0] == 0xA0);
  assert(bus[4].id == 0x1E110002u && bus[4].d.size() == 2 && bus[4].d[1] == 0xA9);
  bus.clear();
  assert(its_g5_can::forward(f, i, -70, 10500, send) == 0);        // both rate limited
  assert(its_g5_can::forward(f, i, -70, 11000, send) == 16 && bus[13].id == 0x1E101000u);  // next seq
  // a map in parts: each part once a minute, not one part per station
  {
    auto part = f;
    Info m = i;
    m.port = 2003;
    assert(its_g5_can::forward(part, m, -70, 20000, send) > 2);
    part.back() ^= 1;
    assert(its_g5_can::forward(part, m, -70, 20100, send) > 2);
    assert(its_g5_can::forward(part, m, -70, 20200, send) == 0 && its_g5_can::forward(f, m, -70, 20300, send) == 0);
    assert(its_g5_can::forward(f, m, -70, 80100, send) > 2);
  }
  // warnings: one per event in 5 s; another event or the cancellation of this one goes at once
  {
    Info w = i;
    w.port = 2002;
    std::vector<uint8_t> d(f.begin(), f.begin() + i.payload);
    const uint8_t denm[] = {0x02,0x01,0xde,0xad,0xbe,0xef, 0x80,0x09,0x1a,0x2b,0x3c,0x09,0x1a,0x14, 0x5f,0x68,0x0b,0x00};
    d.insert(d.end(), denm, denm + sizeof(denm));
    auto passes = [&](uint32_t now) { return its_g5_can::forward(d, w, -70, now, send) > 2; };
    assert(passes(200000));
    d.back() ^= 1;  // the same event, a new speed
    assert(!passes(200100));
    d[i.payload + 12] ^= 1;  // another sequence number
    assert(passes(200200));
    d[i.payload + 6] ^= 0x20;  // it's cancelled
    assert(passes(200300) && !passes(200400) && passes(205300));
    d.resize(i.payload + 3);  // cut short: no read past the end
    passes(300000);
  }

  f[30] = 0x48; assert(!parse(f, i));  // not GeoNetworking
  std::puts("ok");
}
