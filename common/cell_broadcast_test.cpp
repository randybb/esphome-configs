// g++ -std=c++20 -Wall -Wextra -fsanitize=address,undefined common/cell_broadcast_test.cpp -o /tmp/t && /tmp/t
#undef NDEBUG
#include "cell_broadcast.h"
#include <cassert>
#include <cstdio>
using namespace cell_broadcast;

static std::string hex(const std::vector<uint8_t> &v) {
  std::string s = "+CBM: " + std::to_string(v.size()) + "\n";
  char b[3];
  for (uint8_t x : v) {
    snprintf(b, sizeof(b), "%02X", x);
    s += b;
  }
  return s;
}
static std::vector<uint8_t> gsm7(const std::string &t) {  // ASCII letters only, CR padded page
  std::vector<uint8_t> o(82, 0);
  for (size_t i = 0; i < 93; i++) {
    unsigned c = i < t.size() ? t[i] : '\r';
    o[i * 7 / 8] |= c << (i * 7 % 8);
    if (i * 7 % 8 > 1)
      o[i * 7 / 8 + 1] |= c >> (8 - i * 7 % 8);
  }
  return o;
}
static std::vector<uint8_t> ucs2(const std::u16string &t) {
  std::vector<uint8_t> o;
  for (char16_t c : t) {
    o.push_back(c >> 8);
    o.push_back(c & 0xFF);
  }
  while (o.size() < 82) {
    o.push_back(0);
    o.push_back('\r');
  }
  return o;
}
static std::vector<uint8_t> join(std::vector<uint8_t> a, const std::vector<uint8_t> &b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

int main() {
  Receiver r;
  Message m;
  // Known GSM 7 bit vector: "hellohello" = E8329BFD4697D9EC37
  const uint8_t known[] = {0xE8, 0x32, 0x9B, 0xFD, 0x46, 0x97, 0xD9, 0xEC, 0x37};
  assert(decode_gsm7(known, 9, 0) == "hellohello");
  const uint8_t euro[] = {0x9B, 0x32};  // ESC, 'e'
  assert(decode_gsm7(euro, 2, 0) == "€");

  // GSM format, two pages in the wrong order; the space at the page end stays
  auto p1 = hex(join({0x40, 0x01, 0x11, 0x12, 0x0F, 0x12}, gsm7(std::string(92, 'A') + " ")));
  auto p2 = hex(join({0x40, 0x01, 0x11, 0x12, 0x0F, 0x22}, gsm7("END")));
  assert(!r.add(p2, 0, m));
  assert(r.add(p1, 1, m));
  assert(m.id == 4370 && m.serial == 0x4001 && m.text == std::string(92, 'A') + " END");
  assert(!r.add(p1, 2, m) && !r.add(p2, 2, m) && !r.flush(99999, m));  // a repeat
  // Language prefixes
  assert(r.add(hex(join({0x40, 0x02, 0x11, 0x12, 0x10, 0x11}, gsm7("cs\rAhoj"))), 0, m) && m.text == "Ahoj");
  assert(r.add(hex(join({0x40, 0x03, 0x11, 0x1C, 0x11, 0x11}, ucs2(u"\x0063Výstraha: povodeň"))), 0, m));
  assert(m.text == "Výstraha: povodeň" && m.id == 4380 && m.is_test());
  // UMTS format, two UCS2 pages, a surrogate pair; 4383 is 4370 in another language
  auto a = ucs2(u"Žltý kôň ");
  a.push_back(18);
  auto b = ucs2(u"\U0001F6A8!");
  b.push_back(6);
  assert(r.add(hex(join(join({1, 0x11, 0x1F, 0x40, 0x04, 0x48, 2}, a), b)), 0, m));
  assert(m.text == "Žltý kôň \U0001F6A8!" && m.base_id() == 4370 && !m.is_test());
  // A lost page
  assert(!r.add(hex(join({0x40, 0x05, 0x11, 0x13, 0x0F, 0x22}, gsm7("second"))), 1000, m));
  assert(!r.flush(15999, m) && r.flush(16000, m) && m.text == " [...] second");
  // Garbage
  assert(!r.add("+CBM: 88", 0, m) && !r.add("+CBM: 88\n", 0, m) && !r.add("+CBM: 3\n0102ZZ", 0, m));
  assert(!r.add(hex(std::vector<uint8_t>(200, 0xFF)), 0, m));
  assert(!r.add(hex(std::vector<uint8_t>(89, 1)), 0, m));

  using V = std::vector<std::string>;
  assert(split("", 5, true, true).empty());
  assert(split("žltý kôň beží", 8, true, true) == (V{"žltý kôň", "beží"}));
  assert(split("abc defg", 6, true, true) == (V{"abc", "defg"}));
  assert(split("abcdefgh", 3, true, true) == (V{"abc", "def", "gh"}));
  assert(split("a\n\nb", 9, true, true) == (V{"a", "", "b"}));
  assert(split("a\nb", 9, false, false) == (V{"a\nb"}));
  assert(split("žžž", 5, false, false) == (V{"žž", "ž"}));
  puts("ok");
}
