/* lwIP's options for the simulation's lwIP station (test/net/LwipStation.hpp): lwIP 2.2.1 without an operating system
 * (NO_SYS: the raw API, the caller's loop, sys_check_timeouts), as a foreign peer of this stack on the simulation's
 * wire - IPv4 and IPv6 over Ethernet, TCP with every option lwIP has (timestamps, window scaling, SACK as a receiver,
 * keepalive), an out-of-order queue whose length the run chooses. No sockets, no netconn, no DHCP: the station has a
 * fixed address. Sized as a host with room, so that what limits a transfer is the wire or this stack. */
#ifndef KVASIR_LWIPOPTS_H
#define KVASIR_LWIPOPTS_H

#include "kvasir_lwip_port.h"

#define NO_SYS               1
#define SYS_LIGHTWEIGHT_PROT 0
#define LWIP_NETCONN         0
#define LWIP_SOCKET          0
#define LWIP_TIMERS          1

#define LWIP_IPV4                     1
#define LWIP_IPV6                     1
#define LWIP_ARP                      1
#define LWIP_ETHERNET                 1
#define LWIP_ICMP                     1
#define LWIP_UDP                      1
#define LWIP_TCP                      1
#define LWIP_DHCP                     0
#define LWIP_AUTOIP                   0
#define LWIP_IGMP                     0
#define LWIP_DNS                      0
#define LWIP_IPV6_DHCP6               0
#define LWIP_IPV6_SCOPES              1
#define LWIP_IPV6_AUTOCONFIG          0
#define LWIP_IPV6_DUP_DETECT_ATTEMPTS 1
#define LWIP_NETIF_STATUS_CALLBACK    0
#define LWIP_NETIF_LINK_CALLBACK      0
#define ARP_QUEUEING                  1
#define ETH_PAD_SIZE                  0
/* 64-bit pointers: the reassembly helper does not fit in the fragment header (ip6_frag.c). */
#define IPV6_FRAG_COPYHEADER 1

#define LWIP_RAND()        kvasir_lwip_random()
#define LWIP_HOOK_FILENAME "kvasir_lwip_hooks.h"

/* Memory: lwIP's own pools and heap, no malloc - the same run every time. */
#define MEM_LIBC_MALLOC         0
#define MEMP_MEM_MALLOC         0
#define MEM_ALIGNMENT           8
#define MEM_SIZE                (256 * 1024)
#define PBUF_POOL_SIZE          128
#define MEMP_NUM_PBUF           64
#define MEMP_NUM_TCP_PCB        8
#define MEMP_NUM_TCP_PCB_LISTEN 4
#define MEMP_NUM_TCP_SEG        256

/* TCP: a window of 32 KiB, scaled; as much to send. */
#define TCP_MSS                    1460
#define LWIP_WND_SCALE             1
#define TCP_RCV_SCALE              2
#define TCP_WND                    (32 * 1024)
#define TCP_SND_BUF                (32 * 1024)
#define TCP_SND_QUEUELEN           (4 * TCP_SND_BUF / TCP_MSS)
#define TCP_QUEUE_OOSEQ            1
#define TCP_OOSEQ_PBUFS_LIMIT(pcb) kvasir_lwip_ooseq_limit(pcb)
#define LWIP_TCP_SACK_OUT          1
#define LWIP_TCP_MAX_SACK_NUM      4
#define LWIP_TCP_TIMESTAMPS        1
#define LWIP_TCP_KEEPALIVE         1
#define TCP_LISTEN_BACKLOG         1

/* The dynamic ports (RFC 6335 section 6), lwIP's own range; where it starts in it: kvasir_lwip_port.h. */
#define TCP_LOCAL_PORT_RANGE_START        0xc000
#define TCP_LOCAL_PORT_RANGE_END          0xffff
#define TCP_ENSURE_LOCAL_PORT_RANGE(port) kvasir_lwip_first_port(port)

/* What it counted: dropped segments, memory errors, retransmissions (lwip_stats). */
#define LWIP_STATS         1
#define LWIP_STATS_DISPLAY 0

#define LWIP_DEBUG 0

#endif
