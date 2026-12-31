#pragma once

#include "canmore_cpp/CANTransport.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

// Internal to canmore_cpp: the shared connection behind every non-SocketCAN CANTransport

// The maximum number of milliseconds to block for when trying to transmit
// Same as SocketCAN's send timeout. If it elapses the bus is probably broken (nothing is ACKing), but under a heavy
// load blocking up to this long rate limits the caller to the bus speed
#define MAX_BLOCKING_TIME_MS 50

namespace Canmore {

struct CANBitrate {
    uint32_t nominal = 0;
    uint32_t data = 0;  // 0 for classic CAN

    bool known() const { return nominal != 0; }
    bool fd() const { return data != 0; }

    // "1M/5M", "250k"
    std::string str() const;

    // Parses "1M/5M", "250k", "1000000/5000000"
    static CANBitrate parse(const std::string &str);
};

/**
 * @brief A parsed CANTransport spec (see CANTransport for the syntax)
 */
struct CANSpec {
    std::string backend;  // socketcan, gsusb, slcan or cannelloni
    std::string target;   // interface name, adapter serial, serial port path or host:port
    int channel = 0;      // gs_usb channel
    CANBitrate rate;
    bool fdTx = false;  // +fd: transmit CAN FD frames on a CAN FD bus (per transport, not part of the bus)

    // The spec back as a string (without +fd), used to share one bus per device
    std::string str() const;

    // Parses a spec, resolving names registered by canmore_can up
    static CANSpec parse(const std::string &spec);
};

/**
 * @brief One CANTransport's view of a shared bus: its filters and queue of received frames.
 *
 * The bus pushes matching frames onto the queue from its receive thread and wakes eventFd, which the CANTransport
 * polls on.
 */
struct CANBusSubscriber {
    CANBusSubscriber();
    ~CANBusSubscriber();

    std::mutex lock;
    std::deque<CANFrame> queue;
    std::vector<can_filter> filters;
    bool filtersSet = false;
    int eventFd;

    // Same matching as CAN_RAW_FILTER: any filter where (id & mask) == (filter id & mask). None set means all frames
    bool matches(const CANFrame &frame);
    void push(const CANFrame &frame);
};

/**
 * @brief A shared connection to a non-SocketCAN bus. One per spec per process, kept alive by its CANTransports.
 */
class CANBus {
public:
    static std::shared_ptr<CANBus> open(const CANSpec &spec);
    virtual ~CANBus() {}

    const CANBitrate &getRate() const { return rate; }
    virtual std::string describe() const = 0;

    void subscribe(const std::shared_ptr<CANBusSubscriber> &sub);
    void unsubscribe(const CANBusSubscriber *sub);

    /**
     * @brief Transmits a frame on the bus, and loops it back to the other subscribers in this process (as SocketCAN
     * loops frames back to the other sockets on the interface)
     *
     * @param frame The frame to send
     * @param from The subscriber sending it, which doesn't get it back
     * @return true The frame was sent
     */
    bool transmit(const CANFrame &frame, const CANBusSubscriber *from) noexcept;

protected:
    CANBitrate rate;

    // Called by the backend's receive thread for every frame off the bus
    virtual void receive(const CANFrame &frame);

    // Sends a frame, blocking up to MAX_BLOCKING_TIME_MS
    virtual bool send(const CANFrame &frame) noexcept = 0;

private:
    std::mutex subLock;
    std::vector<std::weak_ptr<CANBusSubscriber>> subscribers;
    void deliver(const CANFrame &frame, const CANBusSubscriber *except);
};

/**
 * @brief A USB adapter that sets its own bitrate (gs_usb, slcan).
 *
 * If the spec has no rate, startBus listens to the bus to find it: it starts the adapter listen-only (so it never
 * transmits, ACKs or sends error frames) at each rate the robots use, and takes the first one that hears a valid
 * CANmore heartbeat. Boards send one every 500ms.
 */
class CANAdapterBus : public CANBus {
protected:
    // Configures and starts the adapter. Throws on failure
    virtual void start(const CANBitrate &rate, bool listenOnly) = 0;
    // Takes the adapter off the bus
    virtual void stop() noexcept = 0;

    // Starts at the requested rate, or finds it if it isn't known. Call at the end of the child's constructor
    void startBus(const CANBitrate &requested);

    void receive(const CANFrame &frame) override;

private:
    std::mutex probeLock;
    std::condition_variable probeNotify;
    std::atomic<bool> probing = false;
    bool heardHeartbeat = false;
};

// Backend constructors, in their own files
std::shared_ptr<CANBus> openCannelloniBus(const CANSpec &spec);
std::shared_ptr<CANBus> openSlcanBus(const CANSpec &spec);
std::shared_ptr<CANBus> openGsUsbBus(const CANSpec &spec);

};  // namespace Canmore
