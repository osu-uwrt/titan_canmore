#pragma once

#include "canmore_cpp/CANTransport.hpp"

#include <stdint.h>
#include <vector>

namespace Canmore {

/**
 * @brief cannelloni's UDP framing (protocol version 2), as firmware_simulator's hub and titan_bridge speak it.
 *
 * header:     version (2) | op code (0 = data) | sequence number | frame count (u16, big endian)
 * per frame:  can_id (u32, big endian, Linux flags) | len (u8, | 0x80 for CAN FD) | [CAN FD flags (u8: 1 = BRS)] |
 *             data (none for remote frames)
 *
 * A datagram with no frames is a keepalive. Hubs forget peers they haven't heard from in 10s.
 */
namespace Cannelloni {

    // Keep well under a typical MTU
    static constexpr size_t maxPacket = 1400;

    /**
     * @brief Encodes frames into one datagram. The caller keeps them under maxPacket (one CAN FD frame is at most 70
     * bytes)
     */
    std::vector<uint8_t> encode(const CANFrame *frames, size_t count, uint8_t seq);

    /**
     * @brief Decodes a datagram, appending its frames. Error frames are dropped.
     *
     * @return false The datagram is malformed or not a data datagram
     */
    bool decode(const uint8_t *data, size_t len, std::vector<CANFrame> &frames);

}  // namespace Cannelloni

};  // namespace Canmore
