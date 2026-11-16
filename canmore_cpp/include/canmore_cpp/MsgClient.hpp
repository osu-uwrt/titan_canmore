#pragma once

#include "canmore_cpp/CANTransport.hpp"
#include "canmore_cpp/span_compat.hpp"

#include "canmore/msg_encoding.h"

namespace Canmore {

class ClientMsgHandler {
public:
    virtual void handleMessage(uint8_t subtype, std::span<const uint8_t> data) = 0;
    virtual void handleDecodeError(unsigned int errorCode) = 0;
};

/**
 * @brief Class to act as a CANmore Client for Message frames.
 *
 * This initializes a CAN socket to handle receiving and transmitting the message frames, and provides
 * a simple function to transmit new messages, and users can inherit the MsgHandler class to receive messages
 * or report decode errors.
 */
class MsgClient : public CANTransport {
public:
    /**
     * @brief Creates a new CANmore Message Client
     *
     * @param interface The CAN bus for the client to bind to (see CANTransport for the spec)
     * @param clientId The client ID for this client on the CAN bus
     * @param handler Class to handle incoming messages or report errors
     */
    MsgClient(const std::string &interface, uint8_t clientId, ClientMsgHandler &handler);

    /**
     * @brief Transmits a new canmore message
     *
     * @param subtype The subtype for the message (see CANmore Specification)
     * @param data The message data to transmit
     */
    void transmitMessage(uint8_t subtype, std::span<const uint8_t> data);

    const uint8_t clientId;

protected:
    /*
     * Overrides for CANTransport
     */
    void handleFrame(const CANFrame &frame) override;

private:
    static void decoderErrorCallback(void *arg, unsigned int errorCode) {
        auto client = (MsgClient *) arg;
        client->handler.handleDecodeError(errorCode);
    }

    ClientMsgHandler &handler;
    canmore_msg_encoder_t encoder;
    canmore_msg_decoder_t decoder;
};

};  // namespace Canmore
