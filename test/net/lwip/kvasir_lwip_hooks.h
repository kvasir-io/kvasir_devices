/* LWIP_HOOK_FILENAME of the simulation's lwIP station: the initial sequence number of a connection from the run's
 * seed, so that a run is the same run every time (lwIP's own tcp_next_iss counts up from 6510). */
#ifndef KVASIR_LWIP_HOOKS_H
#define KVASIR_LWIP_HOOKS_H

#include "kvasir_lwip_port.h"

#define LWIP_HOOK_TCP_ISN(local_ip, local_port, remote_ip, remote_port) kvasir_lwip_random()

#endif
