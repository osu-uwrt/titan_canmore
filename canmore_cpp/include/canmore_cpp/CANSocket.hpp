#pragma once

#include "canmore_cpp/CANTransport.hpp"

namespace Canmore {

/**
 * @brief The old SocketCAN-only interface, kept for code that still opens buses by interface index.
 * New code should use CANTransport, which takes a spec and works with every backend.
 *
 * Children override handleFrame(can_id, data) as before.
 */
class CANSocket : public CANTransport {
public:
    CANSocket(int ifIndex, bool forceNoCanFd = false);

    const int ifIndex;

protected:
    /**
     * @brief Handle Frame method to be implemented by children.
     *
     * This method is called a new CAN frame is received
     *
     * @param can_id The CAN ID of the received frame
     * @param data The data in the received frame
     */
    virtual void handleFrame(canid_t can_id, const std::span<const uint8_t> &data) = 0;

    void handleFrame(const CANFrame &frame) override { handleFrame(frame.id, frame.payload()); }
};

};  // namespace Canmore
