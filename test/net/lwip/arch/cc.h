/* lwIP's architecture header for the simulation's lwIP station (test/net/LwipStation.hpp): a Linux process, little
 * endian, the C library's errno; an assertion of lwIP's ends the run with its text (a run that broke one of lwIP's
 * own rules is no run of lwIP's). */
#ifndef KVASIR_LWIP_ARCH_CC_H
#define KVASIR_LWIP_ARCH_CC_H

#include <stdio.h>
#include <stdlib.h>

#define LWIP_ERRNO_INCLUDE    <errno.h>
#define LWIP_ERRNO_STDINCLUDE 1
#define LWIP_TIMEVAL_PRIVATE  0

#define LWIP_PLATFORM_DIAG(x) \
    do { printf x; } while(0)
#define LWIP_PLATFORM_ASSERT(x)                                                            \
    do {                                                                                   \
        fprintf(stderr, "lwIP assertion \"%s\" failed at %s:%d\n", x, __FILE__, __LINE__); \
        abort();                                                                           \
    } while(0)

#endif
