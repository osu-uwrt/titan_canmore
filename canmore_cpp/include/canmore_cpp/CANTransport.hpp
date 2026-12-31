#pragma once

#include "PollFD.hpp"
#include "canmore_cpp/can_compat.h"
#include "canmore_cpp/span_compat.hpp"

#include <memory>
#include <string>
#include <vector>

namespace Canmore {

/**
 * @brief A CAN frame, independent of the backend it came from.
 *
 * The id uses the same encoding as Linux's can_id (CAN_EFF_FLAG for extended ids, CAN_RTR_FLAG for remote frames), so
 * can_filter and the CANmore id macros work on it unchanged.
 */
struct CANFrame {
    canid_t id = 0;
    uint8_t len = 0;
    bool fd = false;
    bool brs = false;
    uint8_t data[CANFD_MAX_DLEN] = {};

    std::span<const uint8_t> payload() const { return std::span<const uint8_t>(data, len); }
};

/**
 * @brief A CAN bus the tools can open, as returned by enumerateCANDevices.
 */
struct CANDeviceInfo {
    // Spec to pass to CANTransport (e.g. "can0", "gsusb0", "cannelloni:127.0.0.1:20000@1M/5M")
    std::string spec;
    // Short name to show the user (the interface or registered name)
    std::string name;
    // Human readable description of what's behind it
    std::string description;
};

/**
 * @brief Lists the CAN buses the tools should discover devices on.
 *
 * This is every SocketCAN interface named can<N> (and vcan<N> if requested, Linux only), every bus brought up with
 * `canmore_can up`, and any specs in the CANMORE_CAN environment variable (comma separated). Raw USB adapters aren't
 * listed, as only one process can own one; bring them up with `canmore_can up` or name them in CANMORE_CAN.
 *
 * @param includeVirtual Also list vcan<N> interfaces
 * @return std::vector<CANDeviceInfo> The buses found
 */
std::vector<CANDeviceInfo> enumerateCANDevices(bool includeVirtual = false);

class CANBus;
struct CANBusSubscriber;

/**
 * @brief A connection to a CAN bus, for any of the supported backends.
 *
 * The spec picks the backend:
 *   - `can0` or `socketcan:can0`: a SocketCAN interface (Linux only). Bitrates come from `ip link`.
 *   - `gsusb[:<serial>][#<channel>][@<rate>]`: a gs_usb/candleLight adapter over libusb
 *   - `slcan:<serial port>[@<rate>]`: an slcan adapter (CANable slcan firmware)
 *   - `cannelloni:<host>:<port>[@<rate>]`: a cannelloni UDP peer, such as firmware_simulator's hub
 *   - a name registered by `canmore_can up` (e.g. `gsusb0`), which is a cannelloni hub on localhost
 *
 * Rates are `@<nominal>` for classic CAN or `@<nominal>/<data>` for CAN FD, with k/M suffixes allowed (`@1M/5M`,
 * `@250k`). A gs_usb or slcan spec without a rate listens to the bus to find it (see CANBus). A cannelloni spec has no
 * bitrate, so its rate only says if the bus is CAN FD.
 *
 * On a CAN FD bus the adapter runs CAN FD (so the bus's CAN FD traffic is fine), but transports send classic frames
 * unless the spec ends in `+fd` (`gsusb0+fd`), since titan_firmware's boards only take classic CANmore frames.
 * SocketCAN keeps sending CAN FD on an interface with a CAN FD MTU, as before.
 *
 * Every CANTransport opened on the same non-SocketCAN spec in a process shares one connection to the device, with
 * the filtering and loopback between them done here the way the kernel does it for SocketCAN.
 *
 * Inheriting classes override handleFrame, which is called for every frame matching the filters set by setRxFilters.
 * The transmitFrame method can be used to transmit frames.
 */
class CANTransport : public PollFDHandler {
public:
    CANTransport(const std::string &spec, bool forceNoCanFd = false);
    virtual ~CANTransport();

    // Disabling copying of CANTransport (since we have a file discriptor)
    CANTransport(CANTransport const &) = delete;
    CANTransport &operator=(CANTransport const &) = delete;

    /**
     * @brief The spec this transport was opened with, as the user gave it. Used to key per-bus singletons.
     */
    const std::string interface;

    /**
     * @brief Get the maximum frame size that can be transmitted by the transport
     *
     * @return size_t The max data length that can be transmitted
     */
    size_t getMaxFrameSize() const { return (useCanFd ? CANFD_MAX_DLEN : CAN_MAX_DLEN); }

    /**
     * @brief The fd that becomes readable when a frame arrives, for callers polling it in their own loop instead of a
     * PollGroup. Call handlePollFd when it's readable
     */
    int getPollFd() const;

    /**
     * @brief Describes the bus for the user, e.g. "gs_usb 0040002C (1M/5M)"
     */
    std::string describe() const;

    /**
     * @brief The bus's rate as a spec suffix ("@1M/5M", "@250k"). SocketCAN rates aren't known here, so those report
     * "@1M/5M" for a CAN FD interface (the rate only matters to cannelloni, where it means CAN FD) and "" otherwise
     */
    std::string getRateSpec() const;

    /**
     * @brief Handles one readable event on getPollFd (one frame), for callers polling it in their own loop
     */
    void handlePollFd() { handleEvent({ .fd = getPollFd(), .events = POLLIN, .revents = POLLIN }); }

protected:
    /**
     * @brief Transmits the requested frame to the CAN ID
     *
     * @param can_id The ID for this CAN frame
     * @param data The data to transmit for this frame
     */
    void transmitFrame(canid_t can_id, const std::span<const uint8_t> &data);

    /**
     * @brief Transmits a frame without throwing an exception. Useful when needing to call in a destructor or siganls
     *
     * @note This function is safe to call in destructors (so long as CANTransport is still valid)
     *
     * @param can_id The can id to transmit to
     * @param data The frame data to transmit
     * @return true The frame was successfully transmitted
     * @return false The frame failed to transmit
     */
    bool transmitFrameNoexcept(canid_t can_id, const uint8_t *data, size_t len) noexcept;

    /**
     * @brief Transmits a frame as given, keeping its classic/CAN FD type and flags (for bridges and tools). CAN FD
     * frames need a CAN FD bus
     *
     * @param frame The frame to transmit
     * @return true The frame was successfully transmitted
     * @return false The frame failed to transmit, or is CAN FD on a classic bus
     */
    bool transmitFrameNoexcept(const CANFrame &frame) noexcept;

    /**
     * @brief Clears the transport of all pending frames
     */
    void clearRxBuffer();

    /**
     * @brief Sets which frames are passed to handleFrame, with the same matching as SocketCAN's CAN_RAW_FILTER.
     * All frames are received until this is called.
     *
     * @param rxFilters The rx filters for the transport to receive
     */
    void setRxFilters(const std::span<can_filter> &rxFilters);

    /**
     * @brief Handle Frame method to be implemented by children.
     *
     * This method is called a new CAN frame is received
     *
     * @param frame The received frame
     */
    virtual void handleFrame(const CANFrame &frame) = 0;

    /*
     * Overrides for PollFD - Implemented by this class
     */
public:
    void populateFds(std::vector<std::weak_ptr<PollFDDescriptor>> &descriptors) override;

protected:
    void handleEvent(const pollfd &fd) override;

    /**
     * @brief Reports if the transport is transmitting in CAN FD mode (detected during initialization).
     *
     * @return true The transport is in CAN FD mode (all frames transmitted as CAN FD frames)
     * @return false The transport is in standard CAN mode (all frames transmitted as standard CAN frames)
     */
    bool usingCanFd() { return useCanFd; }

private:
    bool useCanFd;
    std::shared_ptr<PollFDDescriptor> pollDescriptor;

    // SocketCAN: a raw socket per transport, so the kernel does the filtering
    int socketFd;

    // Everything else: a subscription to the shared bus, woken through its event fd
    std::shared_ptr<CANBus> bus;
    std::shared_ptr<CANBusSubscriber> subscriber;

    void openSocketCAN(const std::string &ifName, bool forceNoCanFd);
    bool transmitSocketCAN(const CANFrame &frame) noexcept;
    CANFrame makeFrame(canid_t can_id, const uint8_t *data, size_t len) const;
};

};  // namespace Canmore
