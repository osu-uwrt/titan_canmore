#pragma once

// linux/can.h on Linux. Elsewhere, just the CAN ids, flags and filters canmore_cpp uses, so everything but the
// socketcan backend still builds (there's no CAN transport off Linux yet)
#ifdef __linux__
#include <linux/can.h>
#else
#include <stdint.h>

typedef uint32_t canid_t;

#define CAN_EFF_FLAG 0x80000000U
#define CAN_RTR_FLAG 0x40000000U
#define CAN_ERR_FLAG 0x20000000U

#define CAN_SFF_MASK 0x000007FFU
#define CAN_EFF_MASK 0x1FFFFFFFU

#define CAN_MAX_DLEN 8
#define CANFD_MAX_DLEN 64

struct can_filter {
    canid_t can_id;
    canid_t can_mask;
};
#endif
