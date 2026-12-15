#pragma once
// Bytes through the modem's PPP link: every packet in and out (TCP/TLS headers included, PPP framing
// not), which is roughly what the operator bills.
// Not counted: what the modem moves by itself (gpsOne XTRA). Reset on every ESP boot.
// In: PPP hands packets straight to the IP stack, its netif has no input function to wrap, so this
// needs the linker flag -Wl,--wrap=ppp_input. Out: the netif's IPv4 output (no IPv6 in this build).
#include <esp_netif.h>
#include <esp_netif_net_stack.h>  // esp_netif_get_netif_impl
#include <lwip/netif.h>
#include <lwip/pbuf.h>

namespace ppp_bytes {

inline uint64_t rx = 0, tx = 0;  // both written only in the lwIP thread
inline netif_output_fn orig_output = nullptr;

inline err_t count_output(struct netif *n, struct pbuf *p, const ip4_addr_t *dst) {
  tx += p->tot_len;
  return orig_output(n, p, dst);
}

// Call from an interval: wraps the PPP netif once it exists (again if it was re-initialised).
inline void hook() {
  esp_netif_t *e = esp_netif_get_handle_from_ifkey("PPP_DEF");
  auto *n = e ? static_cast<struct netif *>(esp_netif_get_netif_impl(e)) : nullptr;
  if (n == nullptr)
    return;
  if (n->output != nullptr && n->output != count_output) {
    orig_output = n->output;
    n->output = count_output;
  }
}

// kB in + out since boot
inline float total_kb() { return (rx + tx) / 1024.0f; }

}  // namespace ppp_bytes

extern "C" {
void __real_ppp_input(void *pcb, struct pbuf *p);
__attribute__((used)) void __wrap_ppp_input(void *pcb, struct pbuf *p) {
  ppp_bytes::rx += p->tot_len;
  __real_ppp_input(pcb, p);
}
}
