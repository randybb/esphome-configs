#pragma once
// ITS-G5 frames from the CAN (can_tx.h on the other side, protocol in home-gitops docs/canopen-nodes.adoc,
// section "ITS-G5 prijímač") -> what is worth telling: DENM warnings and vehicles with a light bar or siren
// on, each once, the first message of each type from a station (a log) and the stations in range.
// The messages are ASN.1 UPER. Only the beginning of a DENM (EN 302 637-3 and TS 103 831, the same bits
// there) and of a CAM (EN 302 637-2, TS 103 900) is decoded. Signatures are not verified.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

namespace its_g5_rx {

// Unaligned PER fields, most significant bit first; ok goes false past the end
struct Bits {
  const uint8_t *data;
  size_t size;  // bytes
  size_t pos{0};
  bool ok{true};

  uint64_t get(unsigned n) {
    if (pos + n > size * 8) {
      ok = false;
      return 0;
    }
    uint64_t v = 0;
    for (; n != 0; n--, pos++)
      v = v << 1 | (data[pos / 8] >> (7 - pos % 8) & 1);
    return v;
  }
  void skip(size_t n) {
    pos += n;
    if (pos > size * 8)
      ok = false;
  }
};

struct Point {
  double lat{NAN}, lon{NAN};  // degrees
};

inline Point get_position(Bits &b) {
  const int64_t lat = int64_t(b.get(31)) - 900000000, lon = int64_t(b.get(32)) - 1800000000;
  b.skip(12 * 3 + 20 + 4);  // confidence ellipse, altitude
  if (lat > 900000000 || lon > 1800000000)
    return {};  // unavailable
  return {lat / 1e7, lon / 1e7};
}

struct Denm {
  uint32_t station{0};
  uint16_t sequence{0};  // with station: the ID of the event
  bool terminated{false};
  Point position;
  uint8_t cause{0}, sub_cause{0};
};

inline bool parse_denm(const uint8_t *data, size_t size, Denm &out) {
  Bits b{data, size};
  b.skip(8);  // protocolVersion
  if (b.get(8) != 1)
    return false;
  b.skip(32);  // stationID
  const bool has_situation = b.get(1);
  b.skip(2);  // location, alacarte
  b.skip(1);  // management: extension
  const uint8_t optional = b.get(5);
  out.station = b.get(32);
  out.sequence = b.get(16);
  b.skip(42 + 42);  // detectionTime, referenceTime
  if (optional & 16) {
    out.terminated = true;
    b.skip(1);
  }
  out.position = get_position(b);
  if (optional & 8)
    b.skip(3);  // relevanceDistance
  if (optional & 4)
    b.skip(2);  // relevanceTrafficDirection
  if (optional & 2)
    b.skip(17);  // validityDuration
  if (optional & 1)
    b.skip(14);  // transmissionInterval
  b.skip(8);     // stationType
  // ponytail: an extended management container would be between here and the situation; none is defined
  if (has_situation) {
    b.skip(1 + 2 + 3);  // extension, optional fields, informationQuality
    b.skip(1);          // eventType: extension
    out.cause = b.get(8);
    out.sub_cause = b.get(8);
  }
  return b.ok && (has_situation || out.terminated);
}

struct Cam {
  uint8_t station_type{0};
  Point position;
  uint8_t role{0};  // VehicleRole: 2 special transport, 4 road work, 5 rescue, 6 emergency, 7 safety car
  bool light_bar{false}, siren{false};
};

// The special vehicle container from the path history on, whose count has path_bits bits
inline bool parse_special_vehicle(Bits b, unsigned path_bits, Cam &out) {
  for (unsigned n = b.get(path_bits); n != 0 && b.ok; n--) {
    const bool has_time = b.get(1);
    b.skip(18 + 18 + 15);
    if (has_time) {
      if (b.get(1))
        return false;  // over 655 s, extended
      b.skip(16);
    }
  }
  if (b.get(1))
    return false;  // a container added later
  const uint8_t type = b.get(3);
  if (!b.ok || type + 1 != out.role)
    return false;
  switch (type) {
    case 1:  // special transport
      b.skip(4);
      break;
    case 3: {  // road works
      const uint8_t optional = b.get(2);
      if (optional & 2)
        b.skip(8);
      break;
    }
    case 4:  // rescue
      break;
    case 5:  // emergency
      b.skip(2);
      break;
    case 6:  // safety car
      b.skip(3);
      break;
    default:
      return true;  // public transport, dangerous goods: no light bar
  }
  const uint8_t in_use = b.get(2);
  if (!b.ok)
    return false;
  out.light_bar = in_use & 2;
  out.siren = in_use & 1;
  return true;
}

// True if the CAM tells the vehicle's role (low frequency container, every 500 ms); the light bar's state
// comes with it when the special vehicle container is there too
inline bool parse_cam(const uint8_t *data, size_t size, Cam &out) {
  Bits b{data, size};
  b.skip(8);
  if (b.get(8) != 2)
    return false;
  b.skip(32 + 16);  // stationID, generationDeltaTime
  b.skip(1);        // camParameters: extension
  const bool has_low = b.get(1), has_special = b.get(1);
  if (b.get(1))
    return false;  // extended basic container
  out.station_type = b.get(8);
  out.position = get_position(b);
  if (!has_low || b.get(1) || b.get(1))  // high frequency container: extension, RSU
    return false;
  const uint8_t optional = b.get(7);
  b.skip(19 + 21 + 2 + 13 + 6 + 16 + 14);  // heading, speed, direction, length, width, acceleration, curvature
  if (b.get(1))
    return false;  // extended curvatureCalculationMode
  b.skip(2 + 20);  // yaw rate
  static const uint8_t SIZES[] = {7, 4, 17, 16, 16, 3};  // accelerationControl ... performanceClass
  for (unsigned i = 0; i < 6; i++) {
    if (optional & (64 >> i))
      b.skip(SIZES[i]);
  }
  if (optional & 1) {  // cenDsrcTollingZone
    if (b.get(1))
      return false;
    b.skip(b.get(1) ? 63 + 27 : 63);
  }
  if (b.get(1))
    return false;  // low frequency container added later
  out.role = b.get(4);
  b.skip(8);  // exteriorLights
  if (!b.ok)
    return false;
  // TS 103 900 limits the path history to 23 points, so its count is shorter, and the protocol version is
  // the same: the one whose container fits the role is right
  if (has_special && !parse_special_vehicle(b, 6, out))
    parse_special_vehicle(b, 5, out);
  return true;
}

inline const char *cause_name(uint8_t cause) {
  switch (cause) {
    case 1: return "traffic jam";
    case 2: return "accident";
    case 3: return "roadworks";
    case 5: return "road impassable";
    case 6: return "slippery road";
    case 7: return "aquaplaning";
    case 9: return "bad road surface";
    case 10: return "obstacle on road";
    case 11: return "animal on road";
    case 12: return "person on road";
    case 14: return "wrong-way driver";
    case 15: return "rescue work";
    case 17: return "extreme weather";
    case 18: return "low visibility";
    case 19: return "heavy rain/snow";
    case 26: return "slow vehicle";
    case 27: return "end of queue";
    case 91: return "broken-down vehicle";
    case 92: return "crashed vehicle";
    case 93: return "human problem";
    case 94: return "stationary vehicle";
    case 95: return "emergency vehicle";
    case 96: return "dangerous curve";
    case 97: return "collision risk";
    case 98: return "signal violation";
    case 99: return "dangerous situation";
    default: return nullptr;
  }
}

// Worth the loud alert
inline bool is_urgent(uint8_t cause) {
  return cause == 2 || cause == 14 || cause == 27 || cause == 95 || cause == 97 || cause == 99;
}

// ", 350 m NE", empty without both positions
inline std::string direction(const Point &from, const Point &to) {
  if (std::isnan(from.lat) || std::isnan(from.lon) || std::isnan(to.lat) || std::isnan(to.lon))
    return "";
  const double rad = M_PI / 180, north = (to.lat - from.lat) * 111195,
               east = (to.lon - from.lon) * 111195 * std::cos(from.lat * rad), m = std::hypot(north, east);
  static const char *const NAMES[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  const char *name = NAMES[static_cast<int>(std::lround(std::atan2(east, north) / rad / 45) + 8) % 8];
  char buf[32];
  if (m < 1000) {
    snprintf(buf, sizeof(buf), ", %d m %s", static_cast<int>(std::lround(m / 10) * 10), name);
  } else {
    snprintf(buf, sizeof(buf), ", %.1f km %s", m / 1000, name);
  }
  return buf;
}

struct Event {
  std::string text;
  bool urgent{false};
  bool log{false};  // only for the log (MQTT), nothing to show
};

inline const char *type_name(uint8_t type) {
  switch (type) {
    case 1: return "pedestrian";
    case 2: return "cyclist";
    case 4: return "motorcycle";
    case 5: return "car";
    case 6: return "bus";
    case 7: return "van";
    case 8: return "truck";
    case 10: return "special";
    case 11: return "tram";
    case 15: return "RSU";
    default: return nullptr;
  }
}

inline const char *port_name(uint16_t port) {
  static const char *const NAMES[] = {"CAM", "DENM", "MAPEM", "SPATEM", "SAEM", "IVIM", "SREM", "SSEM", "CPM"};
  return port >= 2001 && port <= 2009 ? NAMES[port - 2001] : nullptr;
}

class Receiver {
 public:
  bool detailed{false};  // no data to save: the log has a station's type again after 10 min, and cars too

  // With detailed: the message that add() has just completed (UPER, the signature behind it), of a station and
  // type once per RAW_MS; nullptr when there is none. Valid until the next add()
  const uint8_t *raw() const { return raw_ ? buf_ : nullptr; }
  size_t raw_size() const { return size_; }
  uint16_t raw_port() const { return port_; }
  uint16_t raw_key() const { return key_; }
  int8_t raw_rssi() const { return rssi_; }

  // One extended frame from the bus; own is our position. Returns true when there is something to tell
  bool add(uint32_t can_id, const uint8_t *d, size_t len, const Point &own, uint32_t now, Event &out) {
    const uint8_t type = can_id >> 16, seq = can_id >> 12 & 0x0F;
    const uint16_t arg = can_id;
    raw_ = false;
    if (can_id >> 24 != 0x1E)
      return false;
    out = {};
    if (type == 0x02 && len == 8) {  // STATION_INFO
      Station &s = slot(stations_, [&](const Station &e) { return e.key == arg; }, now);
      s.key = arg;
      s.type = d[4];
      s.seen = now;
    } else if (type == 0x10 && len == 8) {  // MSG_START
      port_ = d[2] | d[3] << 8;
      size_ = d[4] | d[5] << 8;
      key_ = d[0] | d[1] << 8;
      seq_ = seq;
      rssi_ = static_cast<int8_t>(d[7]);
      index_ = 0;
      // The rest is not decoded
      active_ = port_ == 2001 || port_ == 2002 || detailed;
      counts_[port_name(port_) != nullptr ? port_ - 2001 : OTHER]++;
      return first(now, out);
    } else if (type == 0x11 && active_) {  // MSG_DATA
      if (seq != seq_ || (arg & 0xFFF) != index_ + 1) {
        active_ = false;
        return false;
      }
      const size_t offset = index_++ * 8, wanted = std::min(size_, sizeof(buf_));
      std::copy_n(d, std::min(len, sizeof(buf_) - offset), buf_ + offset);
      if (offset + len < wanted)
        return false;
      active_ = false;
      raw_ = detailed && size_ <= sizeof(buf_) && raw_due(now);
      return port_ == 2002 ? denm(wanted, own, now, out) : port_ == 2001 && cam(wanted, own, now, out);
    }
    return false;
  }

  // What came since the last call, every message counted, and the stations heard in the last within ms, e.g.
  // "CAM 214, SPATEM 60 from 4 car, 1 RSU"; empty when nothing came
  std::string summary(uint32_t now, uint32_t within) {
    std::string out;
    for (unsigned i = 0; i <= OTHER; i++) {
      if (counts_[i] != 0)
        out += (out.empty() ? "" : ", ") + std::string(i == OTHER ? "other" : port_name(2001 + i)) + " " +
               std::to_string(counts_[i]);
      counts_[i] = 0;
    }
    return out.empty() ? out : out + " from " + in_range(now, within);
  }

  // Stations heard in the last 10 s, e.g. "4 car, 1 tram"
  std::string in_range(uint32_t now, uint32_t within = 10000) const {
    static const uint8_t TYPES[] = {5, 6, 7, 8, 10, 11, 15, 4, 2, 1};
    std::string out;
    int rest = 0;
    auto append = [&](int n, const char *name) {
      if (n != 0)
        out += (out.empty() ? "" : ", ") + std::to_string(n) + " " + name;
    };
    for (const Station &s : stations_)
      rest += heard(s, now, within);
    for (uint8_t type : TYPES) {
      int n = 0;
      for (const Station &s : stations_)
        n += heard(s, now, within) && s.type == type;
      append(n, type_name(type));
      rest -= n;
    }
    append(rest, "other");
    return out.empty() ? "nothing" : out;
  }

 protected:
  static constexpr uint32_t FORGET_MS = 10 * 60 * 1000;  // then the same event is told again
  static constexpr uint32_t LOG_FORGET_MS = 60 * 60 * 1000;
  static constexpr uint32_t RAW_MS = 10 * 1000;
  static constexpr unsigned OTHER = 9;  // in counts_, after the ports with a name

  struct Station {
    uint16_t key{0};
    uint8_t type{0};
    uint32_t seen{0};  // 0 = free
  };
  struct Told {
    uint64_t id{0};
    uint8_t what{0};
    uint32_t seen{0};
  };

  static bool heard(const Station &s, uint32_t now, uint32_t within) { return s.seen != 0 && now - s.seen < within; }

  // The matching entry, or the oldest one to overwrite
  template<typename T, size_t N, typename F> static T &slot(T (&list)[N], F match, uint32_t now) {
    T *oldest = &list[0];
    for (T &e : list) {
      if (e.seen != 0 && match(e))
        return e;
      if (e.seen == 0 || (oldest->seen != 0 && now - e.seen > now - oldest->seen))
        oldest = &e;
    }
    *oldest = {};
    return *oldest;
  }

  // Once per event while it is being received, again when it changes
  template<size_t N>
  static bool is_new(Told (&list)[N], uint64_t id, uint8_t what, uint32_t now, uint32_t forget = FORGET_MS) {
    Told &t = slot(list, [&](const Told &e) { return e.id == id; }, now);
    const bool is_new = t.seen == 0 || t.what != what || now - t.seen > forget;
    t = {id, what, now};
    return is_new;
  }
  bool is_new(uint64_t id, uint8_t what, uint32_t now) { return is_new(told_, id, what, now); }

  // The first message of a type from a station in an hour, e.g. "SPATEM from RSU 1A2B". Not the CAMs of
  // cars, there are many of them and the SIM has little data (unless detailed)
  bool first(uint32_t now, Event &out) {
    uint8_t type = 0;
    for (const Station &s : stations_) {
      if (s.seen != 0 && s.key == key_)
        type = s.type;
    }
    if ((port_ == 2001 && type == 5 && !detailed) ||
        !is_new(logged_, uint32_t(key_) << 16 | port_, 0, now, detailed ? FORGET_MS : LOG_FORGET_MS))
      return false;
    const char *port = port_name(port_), *name = type_name(type);
    char buf[48];
    snprintf(buf, sizeof(buf), "%s%s from %s %04X", port != nullptr ? port : "port ",
             port != nullptr ? "" : std::to_string(port_).c_str(), name != nullptr ? name : "station", key_);
    out = {buf, false, true};
    return true;
  }

  bool raw_due(uint32_t now) {
    const uint64_t id = uint32_t(key_) << 16 | port_;
    Told &t = slot(raws_, [&](const Told &e) { return e.id == id; }, now);
    if (t.seen != 0 && now - t.seen < RAW_MS)
      return false;
    t = {id, 0, now};
    return true;
  }

  bool denm(size_t size, const Point &own, uint32_t now, Event &out) {
    Denm m;
    if (!parse_denm(buf_, size, m) || m.terminated)
      return false;
    if (!is_new(uint64_t(1) << 48 | uint64_t(m.station) << 16 | m.sequence, m.cause, now))
      return false;
    const char *name = cause_name(m.cause);
    out.text = (name != nullptr ? std::string(name) : "warning " + std::to_string(m.cause)) +
               direction(own, m.position);
    out.urgent = is_urgent(m.cause);
    return true;
  }

  bool cam(size_t size, const Point &own, uint32_t now, Event &out) {
    Cam m;
    if (!parse_cam(buf_, size, m) || m.role < 5 || m.role > 7)
      return false;
    static const char *const ROLES[] = {"rescue vehicle", "emergency vehicle", "safety car"};
    if (m.light_bar || m.siren) {
      if (!is_new(key_, 1, now))
        return false;
      out = {std::string(ROLES[m.role - 5]) + (m.siren ? " with siren" : " with lights") + direction(own, m.position),
             true};
      return true;
    }
    // Fire brigade and ambulances also without the light bar, once (a safety car only with it)
    if (m.role == 7 || !is_new(uint64_t(2) << 48 | key_, 0, now))
      return false;
    out = {std::string(ROLES[m.role - 5]) + direction(own, m.position), false};
    return true;
  }

  Station stations_[48]{};
  uint32_t counts_[OTHER + 1]{};  // messages per port since the last summary()
  Told told_[32]{};
  Told logged_[64]{};
  Told raws_[64]{};
  uint8_t buf_[2304];  // the longest 802.11 packet
  bool active_{false}, raw_{false};
  int8_t rssi_{0};
  uint8_t seq_{0};
  uint16_t port_{0}, key_{0}, index_{0};
  size_t size_{0};
};

inline Receiver receiver;

}  // namespace its_g5_rx
