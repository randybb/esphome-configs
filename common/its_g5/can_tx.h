#pragma once
// ITS-G5 receiver -> CAN, protocol in home-gitops docs/canopen-nodes.adoc, section "ITS-G5 prijímač":
// 29-bit IDs 0x1E<type><arg>, little endian. STATION_POS + STATION_INFO 1 Hz per station, the facility
// message (UPER as received) as MSG_START + MSG_DATA frames, rate limited per station and port. Before it
// MSG_HEAD: the packet's bytes in front of the message (802.11 to BTP), so head + message = the packet as heard.
// send(id, data, len) puts one extended frame on the bus and returns false if it could not.

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "decode.h"

namespace its_g5_can {

static constexpr uint32_t BASE = 0x1E000000;
static constexpr uint32_t STATION_POS = 0x01, STATION_INFO = 0x02, MSG_START = 0x10, MSG_DATA = 0x11, MSG_HEAD = 0x12;

inline uint32_t can_id(uint32_t type, uint32_t arg) { return BASE | type << 16 | (arg & 0xFFFF); }

inline uint16_t station_key(uint64_t addr) { return (addr ^ addr >> 16 ^ addr >> 32 ^ addr >> 48) & 0xFFFF; }

inline void le16(uint8_t *p, uint16_t v) {
  p[0] = v;
  p[1] = v >> 8;
}
inline void le32(uint8_t *p, uint32_t v) {
  le16(p, v);
  le16(p + 2, v >> 16);
}

// Minimum time between two messages of a station on a port.
// ponytail: an event's DENM is limited to one per 5 s even when it changed (speed, position); the 10 kB/s
// bus budget is not implemented yet.
inline uint32_t period_ms(uint16_t port) {
  switch (port) {
    case 2002: return 5000;                // DENM
    case 2003: case 2006: return 60000;    // MAPEM, IVIM
    default: return 1000;                  // CAM, SPATEM, CPM, VAM, others
  }
}

// What a message's rate limit counts as the same. A big map comes in parts (layerID; K5 in Banska Bystrica),
// one MAPEM each from the same station: there, and for IVIM, every different message has its own 60 s.
// DENM: every event (actionID), and its cancellation, has its own 5 s, so a car's hard braking isn't lost behind
// its "traffic jam" and an RSU's roadworks don't hide each other. In UPER that's the 8 bytes after the
// ItsPduHeader: which optional fields there are (termination among them), actionID, then the top 7 bits of detectionTime.
inline uint64_t limit_key(const std::vector<uint8_t> &frame, const its_g5_decode::Info &i) {
  uint64_t key = i.addr ^ (uint64_t(i.port) << 48) ^ 0x8000000000000000ULL;
  if (i.port == 2002 || i.port == 2003 || i.port == 2006) {
    const size_t from = i.port == 2002 ? i.payload + 6 : i.payload;
    const size_t to = i.port == 2002 && from + 8 < frame.size() ? from + 8 : frame.size();
    uint32_t hash = 2166136261u;  // FNV-1a
    for (size_t k = from; k < to; k++)
      hash = (hash ^ frame[k]) * 16777619u;
    key ^= hash;
  }
  return key;
}

static uint8_t seq = 0;

// Sends what the frame warrants; returns the number of CAN frames sent.
template<typename Send>
size_t forward(const std::vector<uint8_t> &frame, const its_g5_decode::Info &i, float rssi, uint32_t now, Send send) {
  const uint16_t key = station_key(i.addr);
  const int8_t rssi8 = static_cast<int8_t>(std::fmax(-128.0f, std::fmin(127.0f, std::round(rssi))));
  const uint8_t flags = i.secured ? 1 : 0;
  size_t sent = 0;

  if (its_g5_decode::due(i.addr, now, 1000)) {
    uint8_t pos[8], info[8];
    le32(pos, static_cast<int32_t>(std::lround(i.lat * 1e7)));
    le32(pos + 4, static_cast<int32_t>(std::lround(i.lon * 1e7)));
    le16(info, static_cast<int16_t>(std::lround(i.speed_kmh / 0.036f)));
    le16(info + 2, static_cast<uint16_t>(std::lround(i.heading * 10)));
    info[4] = i.station_type;
    info[5] = i.port >= 2000 && i.port < 2256 ? i.port - 2000 : 0;
    info[6] = flags;
    info[7] = rssi8;
    sent += send(can_id(STATION_POS, key), pos, 8);
    sent += send(can_id(STATION_INFO, key), info, 8);
  }

  if (i.payload == 0 || i.payload >= frame.size())
    return sent;
  // Own slot per station and port (a map: per part, DENM: per event), apart from the station's 1 Hz slot above
  if (!its_g5_decode::due(limit_key(frame, i), now, period_ms(i.port)))
    return sent;
  const size_t len = frame.size() - i.payload;
  if (len > 4095 * 8)
    return sent;
  const uint8_t s = seq++ & 0x0F;
  // Without it the message is still good: a frame that could not be sent only ends the head
  for (size_t index = 1, off = 0; off < i.payload; index++, off += 8) {
    if (!send(can_id(MSG_HEAD, s << 12 | index), frame.data() + off, i.payload - off < 8 ? i.payload - off : 8))
      break;
    sent++;
  }
  uint8_t start[8];
  le16(start, key);
  le16(start + 2, i.port);
  le16(start + 4, len);
  start[6] = flags;
  start[7] = rssi8;
  if (!send(can_id(MSG_START, s << 12), start, 8))
    return sent;  // the receiver drops a transfer with a missing frame anyway
  sent++;
  const uint8_t *p = frame.data() + i.payload;
  for (size_t index = 1, off = 0; off < len; index++, off += 8) {
    if (!send(can_id(MSG_DATA, s << 12 | index), p + off, len - off < 8 ? len - off : 8))
      return sent;
    sent++;
  }
  return sent;
}

}  // namespace its_g5_can
