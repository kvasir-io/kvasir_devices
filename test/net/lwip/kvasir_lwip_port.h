/* What the simulation sets for its lwIP station (test/net/LwipStation.hpp), and what lwIP asks of it: lwIP keeps all
 * of its state in globals of its own, so there is one station a process, and these are its knobs. */
#ifndef KVASIR_LWIP_PORT_H
#define KVASIR_LWIP_PORT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* sys_now(): the station's clock in milliseconds, set by the station before it calls into lwIP. */
extern uint32_t kvasir_lwip_now_ms;
/* LWIP_RAND() and the initial sequence numbers (LWIP_HOOK_TCP_ISN) are drawn from this, xorshift32: the run's seed. */
extern uint32_t kvasir_lwip_random_state;
/* How many pbufs a connection keeps out of order; past that lwIP throws away the segments above the limit - SACKed
 * ones too (tcp_in.c, tcp_receive: TCP_OOSEQ_PBUFS_LIMIT, tcp_remove_sacks_gt). 0xFFFF: no limit. */
extern uint16_t kvasir_lwip_ooseq_pbufs;
/* How often lwIP threw out-of-order segments away for that limit: what our sender met as reneging. */
extern uint32_t kvasir_lwip_ooseq_discards;

uint32_t kvasir_lwip_random(void);
/* TCP_ENSURE_LOCAL_PORT_RANGE(port): the random number lwIP's TCP starts its local ports from (tcp.c, tcp_init), in the
 * range of the dynamic ports as lwIP's own macro has it, but never the last one. tcp_new_port counts up before it
 * compares with the range's end: from 65535 its 16 bits go to 0, the value tcp_connect takes for "no port free"
 * (ERR_BUF), and the station's first connection ends without a frame. */
uint16_t kvasir_lwip_first_port(uint32_t random);
/* TCP_OOSEQ_PBUFS_LIMIT(pcb): the limit, and a discard counted when the queue lwIP is about to cut is over it.
 * connection: lwIP's struct tcp_pcb, which its own headers declare only after this one. */
uint16_t kvasir_lwip_ooseq_limit(void const* connection);

#ifdef __cplusplus
}
#endif

#endif
