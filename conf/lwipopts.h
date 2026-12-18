// lwIP options for the Seedoomba main firmware (FreeRTOS + sockets).
// Based on pico-examples pico_w/wifi/freertos (BSD-3).
#ifndef _LWIPOPTS_H
#define _LWIPOPTS_H

#define NO_SYS                      0     // lwIP runs its own tcpip_thread (FreeRTOS)
#define LWIP_SOCKET                 1     // hmi_ws.c uses the socket API
#define MEM_SIZE                    16000 // HMI page goes out in 60+ KB of TCP sends
#include "lwipopts_examples_common.h"

#define TCPIP_THREAD_STACKSIZE      1024
#define DEFAULT_THREAD_STACKSIZE    1024
#define DEFAULT_RAW_RECVMBOX_SIZE   8
#define DEFAULT_UDP_RECVMBOX_SIZE   8
#define DEFAULT_TCP_RECVMBOX_SIZE   8
#define DEFAULT_ACCEPTMBOX_SIZE     8
#define TCPIP_MBOX_SIZE             8
#define LWIP_TIMEVAL_PRIVATE        0
#define LWIP_TCPIP_CORE_LOCKING_INPUT 1
#define LWIP_SO_RCVTIMEO            1
#define LWIP_SO_SNDTIMEO            1     // page send gives up after 2 s
#define MEMP_NUM_NETCONN            8     // listen + 4 clients + DHCP + spare
#define MEMP_NUM_TCP_PCB            8
#define MEMP_NUM_TCP_PCB_LISTEN     2
#define MEMP_NUM_UDP_PCB            4
#define SO_REUSE                    1

#endif
