#pragma once
// Decodes +CBM URCs (3GPP TS 23.041 PDU in hex: the 88 B GSM page or the UMTS/LTE message with all
// pages) into UTF-8 text, joins the pages and drops repeats. No ESPHome in here, see
// cell_broadcast_test.cpp. Also splits UTF-8 text for the mesh and the OLED.
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

namespace cell_broadcast {

struct Message {
  uint16_t id{0}, serial{0};
  std::string text;  // " [...] " in place of a page that never came

  // 4383-4395 are 4370-4382 in an additional language
  uint16_t base_id() const { return this->id >= 4383 && this->id <= 4395 ? this->id - 13 : this->id; }
  bool is_test() const { return this->base_id() >= 4380 && this->base_id() <= 4382; }
};

inline void put_utf8(std::string &out, uint32_t c) {
  if (c < 0x80) {
    out += char(c);
  } else if (c < 0x800) {
    out += char(0xC0 | c >> 6);
    out += char(0x80 | (c & 0x3F));
  } else if (c < 0x10000) {
    out += char(0xE0 | c >> 12);
    out += char(0x80 | (c >> 6 & 0x3F));
    out += char(0x80 | (c & 0x3F));
  } else {
    out += char(0xF0 | c >> 18);
    out += char(0x80 | (c >> 12 & 0x3F));
    out += char(0x80 | (c >> 6 & 0x3F));
    out += char(0x80 | (c & 0x3F));
  }
}

// TS 23.038 GSM 7 bit default alphabet with its extension table
inline std::string decode_gsm7(const uint8_t *data, size_t len, size_t skip) {
  static const uint16_t BASE[128] = {
      '@',   0xA3,  '$',   0xA5,  0xE8,  0xE9,  0xF9,  0xEC,  0xF2,  0xC7,  '\n',  0xD8,  0xF8,  '\r',  0xC5,  0xE5,
      0x394, '_',   0x3A6, 0x393, 0x39B, 0x3A9, 0x3A0, 0x3A8, 0x3A3, 0x398, 0x39E, 0,     0xC6,  0xE6,  0xDF,  0xC9,
      ' ',   '!',   '"',   '#',   0xA4,  '%',   '&',   '\'',  '(',   ')',   '*',   '+',   ',',   '-',   '.',   '/',
      '0',   '1',   '2',   '3',   '4',   '5',   '6',   '7',   '8',   '9',   ':',   ';',   '<',   '=',   '>',   '?',
      0xA1,  'A',   'B',   'C',   'D',   'E',   'F',   'G',   'H',   'I',   'J',   'K',   'L',   'M',   'N',   'O',
      'P',   'Q',   'R',   'S',   'T',   'U',   'V',   'W',   'X',   'Y',   'Z',   0xC4,  0xD6,  0xD1,  0xDC,  0xA7,
      0xBF,  'a',   'b',   'c',   'd',   'e',   'f',   'g',   'h',   'i',   'j',   'k',   'l',   'm',   'n',   'o',
      'p',   'q',   'r',   's',   't',   'u',   'v',   'w',   'x',   'y',   'z',   0xE4,  0xF6,  0xF1,  0xFC,  0xE0};
  std::string out;
  bool escape = false;
  for (size_t i = skip; i < len * 8 / 7; i++) {
    size_t bit = i * 7;
    uint16_t w = data[bit / 8] | (bit / 8 + 1 < len ? data[bit / 8 + 1] << 8 : 0);
    uint8_t c = w >> bit % 8 & 0x7F;
    if (c == 0x1B) {
      escape = true;
      continue;
    }
    uint32_t u = BASE[c];
    if (escape) {
      switch (c) {
        case 0x14: u = '^'; break;
        case 0x28: u = '{'; break;
        case 0x29: u = '}'; break;
        case 0x2F: u = '\\'; break;
        case 0x3C: u = '['; break;
        case 0x3D: u = '~'; break;
        case 0x3E: u = ']'; break;
        case 0x40: u = '|'; break;
        case 0x65: u = 0x20AC; break;
        default: break;
      }
      escape = false;
    }
    if (u != '\r')  // the padding of a page
      put_utf8(out, u);
  }
  return out;
}

inline std::string decode_ucs2(const uint8_t *data, size_t len) {
  std::string out;
  for (size_t i = 0; i + 1 < len; i += 2) {
    uint32_t u = data[i] << 8 | data[i + 1];
    if (u >= 0xD800 && u < 0xDC00 && i + 3 < len) {
      uint32_t low = data[i + 2] << 8 | data[i + 3];
      if (low >= 0xDC00 && low < 0xE000) {
        u = 0x10000 + ((u - 0xD800) << 10) + (low - 0xDC00);
        i += 2;
      }
    }
    if (u != '\r' && u != 0)
      put_utf8(out, u);
  }
  return out;
}

// Data coding scheme of a CBS message, TS 23.038 chapter 5; empty for 8 bit data
inline std::string decode_page(uint8_t dcs, const uint8_t *data, size_t len) {
  if (dcs == 0x10)
    return decode_gsm7(data, len, 3);  // language and CR first
  if (dcs == 0x11)
    return len > 2 ? decode_ucs2(data + 2, len - 2) : "";
  uint8_t group = dcs >> 4, charset = 0;
  if ((group >= 4 && group <= 7) || group == 9) {
    charset = dcs >> 2 & 3;
  } else if (group == 15) {
    charset = dcs >> 2 & 1;
  }
  if (charset == 0)
    return decode_gsm7(data, len, 0);
  return charset == 2 ? decode_ucs2(data, len) : "";
}

class Receiver {
 public:
  // A +CBM URC with its payload line; true once `out` is a complete message not seen before
  bool add(const std::string &urc, uint32_t now, Message &out) {
    size_t nl = urc.find('\n');
    if (nl == std::string::npos)
      return false;
    std::vector<uint8_t> pdu;
    for (size_t i = nl + 1; i + 1 < urc.size() && isxdigit(uint8_t(urc[i])) && isxdigit(uint8_t(urc[i + 1])); i += 2)
      pdu.push_back(strtoul(urc.substr(i, 2).c_str(), nullptr, 16));
    const uint8_t *d = pdu.data();
    if (pdu.size() > 6 && pdu.size() <= 88) {  // GSM: serial, id, DCS, page/pages, 82 B
      uint8_t page = d[5] >> 4, total = d[5] & 15;
      if (page == 0 || total == 0 || page > total)
        page = total = 1;
      return this->add_page_(d[2] << 8 | d[3], d[0] << 8 | d[1], page, total, decode_page(d[4], d + 6, pdu.size() - 6),
                             now, out);
    }
    // UMTS/LTE: type 1, id, serial, DCS, pages, then 82 B and the used length per page
    if (pdu.size() < 7 + 83 || d[0] != 1)
      return false;
    std::string text;
    for (size_t p = 0; p < d[6] && 7 + (p + 1) * 83 <= pdu.size(); p++) {
      const uint8_t *page = d + 7 + p * 83;
      text += decode_page(d[5], page, std::min<size_t>(page[82], 82));
    }
    return this->add_page_(d[1] << 8 | d[2], d[3] << 8 | d[4], 1, 1, text, now, out);
  }

  // A message whose pages stopped coming; call it every few seconds until false
  bool flush(uint32_t now, Message &out) {
    for (size_t i = 0; i < this->pending_.size(); i++) {
      if (now - this->pending_[i].last >= 15000)
        return this->finish_(i, out);
    }
    return false;
  }

 protected:
  struct Pending {
    uint16_t id, serial;
    uint32_t last;
    std::vector<std::pair<bool, std::string>> pages;
  };

  bool add_page_(uint16_t id, uint16_t serial, uint8_t page, uint8_t total, const std::string &text, uint32_t now,
                 Message &out) {
    for (uint32_t key : this->seen_) {
      if (key == (uint32_t(id) << 16 | serial))
        return false;
    }
    size_t i = 0;
    while (i < this->pending_.size() && (this->pending_[i].id != id || this->pending_[i].serial != serial))
      i++;
    if (i == this->pending_.size())
      this->pending_.push_back({id, serial, now, {}});
    Pending &p = this->pending_[i];
    if (p.pages.size() < total)
      p.pages.resize(total);
    p.last = now;
    p.pages[page - 1] = {true, text};
    for (auto &it : p.pages) {
      if (!it.first)
        return false;
    }
    return this->finish_(i, out);
  }

  bool finish_(size_t i, Message &out) {
    Pending p = std::move(this->pending_[i]);
    this->pending_.erase(this->pending_.begin() + i);
    this->seen_.push_back(uint32_t(p.id) << 16 | p.serial);
    if (this->seen_.size() > 16)
      this->seen_.erase(this->seen_.begin());
    out = {p.id, p.serial, ""};
    for (auto &it : p.pages)
      out.text += it.first ? it.second : " [...] ";
    while (!out.text.empty() && (out.text.back() == ' ' || out.text.back() == '\n'))
      out.text.pop_back();
    return true;
  }

  std::vector<Pending> pending_;
  std::vector<uint32_t> seen_;
};

inline Receiver receiver;  // for the lambdas; an ESPHome global is declared before the includes

// Parts of at most `max` bytes (or characters), broken at a space where there is one; with `lines`
// also at every line feed
inline std::vector<std::string> split(const std::string &text, size_t max, bool characters, bool lines) {
  std::vector<std::string> out;
  size_t pos = 0;
  while (pos < text.size()) {
    size_t end = pos, used = 0, space = 0;
    bool newline = false;
    while (end < text.size()) {
      if (lines && text[end] == '\n') {
        newline = true;
        break;
      }
      size_t next = end + 1;
      while (next < text.size() && (text[next] & 0xC0) == 0x80)
        next++;
      size_t cost = characters ? 1 : next - end;
      if (used + cost > max)
        break;
      if (text[end] == ' ')
        space = end;
      used += cost;
      end = next;
    }
    if (end < text.size() && !newline && text[end] != ' ' && space > pos)
      end = space;
    if (end == pos && !newline)
      end = text.size();  // max below one character
    out.push_back(text.substr(pos, end - pos));
    pos = end;
    if (pos < text.size() && (newline || text[pos] == ' '))
      pos++;
  }
  return out;
}

}  // namespace cell_broadcast
