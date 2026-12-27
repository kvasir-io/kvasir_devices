/* The simulation's lwIP station's port (NO_SYS: sys_now() is all lwIP asks of the system), and its knobs
 * (kvasir_lwip_port.h). */
#include "kvasir_lwip_port.h"

#include "lwip/pbuf.h"
#include "lwip/priv/tcp_priv.h"
#include "lwip/sys.h"
#include "lwip/tcp.h"

uint32_t kvasir_lwip_now_ms         = 0;
uint32_t kvasir_lwip_random_state   = 1;
uint16_t kvasir_lwip_ooseq_pbufs    = 0xFFFF;
uint32_t kvasir_lwip_ooseq_discards = 0;

u32_t sys_now(void) { return kvasir_lwip_now_ms; }

/* xorshift32 (Marsaglia, "Xorshift RNGs", 2003, the triple 13, 17, 5). */
uint32_t kvasir_lwip_random(void) {
    uint32_t x = kvasir_lwip_random_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    kvasir_lwip_random_state = x;
    return x;
}

uint16_t kvasir_lwip_first_port(uint32_t random) {
    uint32_t const span = TCP_LOCAL_PORT_RANGE_END - TCP_LOCAL_PORT_RANGE_START;
    uint32_t const port = random & span;
    return (uint16_t)(TCP_LOCAL_PORT_RANGE_START + (port == span ? 0 : port));
}

/* Called by tcp_receive (tcp_in.c) after a segment went into the out-of-order queue, which it then walks and cuts where
 * the pbufs counted pass the limit. */
uint16_t kvasir_lwip_ooseq_limit(void const* connection) {
    const struct tcp_pcb* pcb    = connection;
    uint32_t              queued = 0;
    for(const struct tcp_seg* segment = pcb->ooseq; segment != NULL; segment = segment->next) {
        queued += pbuf_clen(segment->p);
    }
    if(queued > kvasir_lwip_ooseq_pbufs) { ++kvasir_lwip_ooseq_discards; }
    return kvasir_lwip_ooseq_pbufs;
}
