#pragma once
// Bytes through the modem's PPP link, counted on the lwIP netif: every IP packet in and out
// (TCP/TLS headers included, PPP framing not), which is roughly what the operator bills.
// Not counted: what the modem moves by itself (gpsOne XTRA). Reset on every ESP boot.
#include <esp_netif.h>
#include <esp_netif_net_stack.h>  // esp_netif_get_netif_impl
#include <lwip/netif.h>
#include <lwip/pbuf.h>

namespace ppp_bytes {

inline uint64_t rx = 0, tx = 0;  // both touched only in the lwIP thread
inline netif_input_fn orig_input = nullptr;
inline netif_output_fn orig_output = nullptr;

inline err_t count_input(struct pbuf *p, struct netif *n) {
  rx += p->tot_len;
  return orig_input(p, n);
}

inline err_t count_output(struct netif *n, struct pbuf *p, const ip4_addr_t *dst) {
  tx += p->tot_len;
  return orig_output(n, p, dst);
}

// Call from an interval: wraps the PPP netif once it exists (again if it was re-initialised).
inline void hook() {
  esp_netif_t *e = esp_netif_get_handle_from_ifkey("PPP_DEF");
  auto *n = e ? static_cast<struct netif *>(esp_netif_get_netif_impl(e)) : nullptr;
  if (n == nullptr || n->input == nullptr || n->output == nullptr)
    return;
  if (n->input != count_input) {
    orig_input = n->input;
    n->input = count_input;
  }
  if (n->output != count_output) {
    orig_output = n->output;
    n->output = count_output;
  }
}

// kB in + out since boot
inline float total_kb() { return (rx + tx) / 1024.0f; }

}  // namespace ppp_bytes
