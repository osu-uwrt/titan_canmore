#include "canmore_cpp/CANTransport.hpp"

#include "CANBus.hpp"
#include "canmore_cpp/FdCompat.hpp"

#include "canmore/msg_encoding.h"

#include <algorithm>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/can.h>
#include <linux/can/raw.h>
#endif

using namespace Canmore;

static_assert(CANMORE_MAX_FD_FRAME_SIZE == CANFD_MAX_DLEN, "CANmore and Linux definitions do not match");
static_assert(CANMORE_MAX_FRAME_SIZE == CAN_MAX_DLEN, "CANmore and Linux definitions do not match");

CANTransport::CANTransport(const std::string &spec, bool forceNoCanFd): interface(spec), useCanFd(false), socketFd(-1) {
    CANSpec parsed = CANSpec::parse(spec);

    if (parsed.backend == "socketcan") {
        openSocketCAN(parsed.target, forceNoCanFd);
        pollDescriptor = PollFDDescriptor::create(*this, socketFd, POLLIN);
        return;
    }

    bus = CANBus::open(parsed);
    useCanFd = bus->getRate().fd() && parsed.fdTx && !forceNoCanFd;

    subscriber = std::make_shared<CANBusSubscriber>();
    bus->subscribe(subscriber);
    pollDescriptor = PollFDDescriptor::create(*this, subscriber->eventFd, POLLIN);
}

CANTransport::~CANTransport() {
    if (socketFd >= 0) {
        close(socketFd);
        socketFd = -1;
    }
    if (bus) {
        bus->unsubscribe(subscriber.get());
    }
}

std::string CANTransport::describe() const {
    if (bus)
        return bus->describe();
    return "SocketCAN " + interface + (useCanFd ? " (CAN FD)" : "");
}

std::string CANTransport::getRateSpec() const {
    if (bus)
        return (bus->getRate().known() ? "@" + bus->getRate().str() : "");
    return (useCanFd ? "@1M/5M" : "");
}

int CANTransport::getPollFd() const {
    return (bus ? subscriber->eventFd : socketFd);
}

void CANTransport::populateFds(std::vector<std::weak_ptr<PollFDDescriptor>> &descriptors) {
    descriptors.push_back(pollDescriptor);
}

CANFrame CANTransport::makeFrame(canid_t can_id, const uint8_t *data, size_t len) const {
    CANFrame frame;
    frame.id = can_id;
    frame.len = len;
    frame.fd = useCanFd;
    frame.brs = useCanFd;
    std::copy_n(data, len, frame.data);
    return frame;
}

static void checkLength(bool useCanFd, size_t len) {
    if (!useCanFd) {
        if (len > CAN_MAX_DLEN) {
            throw std::logic_error("Attempting to transmit packet greater than maximum CAN data length");
        }
    }
    else {
        if (len > CANFD_MAX_DLEN) {
            throw std::logic_error("Attempting to transmit packet greater than maximum CAN data length");
        }
        if (canmore_fd_dlc2len(canmore_fd_len2dlc(len)) != len) {
            throw std::logic_error("Invalid CAN FD frame length: " + std::to_string(len));
        }
    }
}

bool CANTransport::transmitFrameNoexcept(canid_t can_id, const uint8_t *data, size_t len) noexcept {
    try {
        checkLength(useCanFd, len);
    } catch (std::exception &) {
        return false;
    }

    CANFrame frame = makeFrame(can_id, data, len);
    if (bus)
        return bus->transmit(frame, subscriber.get());
    else
        return transmitSocketCAN(frame);
}

bool CANTransport::transmitFrameNoexcept(const CANFrame &frame) noexcept {
    // Frames forwarded as they came (hubs, bridges) can be CAN FD on any CAN FD bus
    bool fdBus = (bus ? bus->getRate().fd() : useCanFd);
    if (frame.fd && !fdBus)
        return false;
    if (frame.len > (frame.fd ? CANFD_MAX_DLEN : CAN_MAX_DLEN))
        return false;

    if (bus)
        return bus->transmit(frame, subscriber.get());
    else
        return transmitSocketCAN(frame);
}

void CANTransport::transmitFrame(canid_t can_id, const std::span<const uint8_t> &data) {
    checkLength(useCanFd, data.size());

    CANFrame frame = makeFrame(can_id, data.data(), data.size());
    if (bus) {
        if (!bus->transmit(frame, subscriber.get())) {
            throw std::runtime_error("CAN write failed on " + bus->describe());
        }
    }
    else if (!transmitSocketCAN(frame)) {
        throw std::system_error(errno, std::generic_category(), (useCanFd ? "CANFD write" : "CAN write"));
    }
}

void CANTransport::setRxFilters(const std::span<can_filter> &rxFilters) {
    if (bus) {
        std::unique_lock<std::mutex> guard(subscriber->lock);
        subscriber->filters.assign(rxFilters.begin(), rxFilters.end());
        subscriber->filtersSet = true;
        return;
    }

#ifdef __linux__
    if (setsockopt(socketFd, SOL_CAN_RAW, CAN_RAW_FILTER, rxFilters.data(), rxFilters.size_bytes()) < 0) {
        throw std::system_error(errno, std::generic_category(), "CAN setsockopt");
    }
#endif
}

void CANTransport::clearRxBuffer() {
    if (bus) {
        std::unique_lock<std::mutex> guard(subscriber->lock);
        subscriber->queue.clear();
        FdCompat::clearEvent(subscriber->eventFd);
        return;
    }

#ifdef __linux__
    struct pollfd fd = { .fd = socketFd, .events = POLLIN, .revents = 0 };

    // Loop until poll reports no data left in rx buffer
    while (true) {
        if (poll(&fd, 1, 0) < 0) {
            throw std::system_error(errno, std::generic_category(), "CAN Flush Poll");
        }
        else if (!(fd.revents & POLLIN)) {
            break;
        }

        if (!useCanFd) {
            struct can_frame frame;
            if (read(socketFd, &frame, sizeof(frame)) != sizeof(frame)) {
                throw std::system_error(errno, std::generic_category(), "CAN Flush Read");
            }
        }
        else {
            struct canfd_frame frame;
            if (read(socketFd, &frame, sizeof(frame)) != sizeof(frame)) {
                throw std::system_error(errno, std::generic_category(), "CANFD Flush Read");
            }
        }
    }
#endif
}

void CANTransport::handleEvent(const pollfd &fd) {
    if (bus) {
        if (fd.revents & POLLIN) {
            // One frame per event like a socket read (RegMappedCANClient relies on it), staying readable while more
            // are queued. Handled without the lock held, since handlers can transmit
            CANFrame frame;
            {
                std::unique_lock<std::mutex> guard(subscriber->lock);
                if (subscriber->queue.empty()) {
                    FdCompat::clearEvent(subscriber->eventFd);
                    return;
                }
                frame = subscriber->queue.front();
                subscriber->queue.pop_front();
                if (subscriber->queue.empty())
                    FdCompat::clearEvent(subscriber->eventFd);
            }
            handleFrame(frame);
        }
        if (fd.revents & (POLLERR | POLLHUP)) {
            throw std::runtime_error("CAN bus event fd unexpectedly closed");
        }
        return;
    }

#ifdef __linux__
    if (fd.revents & POLLIN) {
        union {
            struct can_frame frame;
            struct canfd_frame fdframe;
        } canu;

        int readSize = read(socketFd, &canu, sizeof(canu));

        CANFrame frame;
        if (readSize < 0) {
            throw std::system_error(errno, std::generic_category(), "CAN read");
        }
        else if (useCanFd && readSize == sizeof(canu.fdframe)) {
            frame.id = canu.fdframe.can_id;
            frame.len = std::min<size_t>(canu.fdframe.len, CANFD_MAX_DLEN);
            frame.fd = true;
            frame.brs = (canu.fdframe.flags & CANFD_BRS) != 0;
            std::copy_n(canu.fdframe.data, frame.len, frame.data);
            handleFrame(frame);
        }
        else if (readSize == sizeof(canu.frame)) {
            // Needs to be can_dlc (deprected) because NVIDIA
            frame.id = canu.frame.can_id;
            frame.len = std::min<size_t>(canu.frame.can_dlc, CAN_MAX_DLEN);
            std::copy_n(canu.frame.data, frame.len, frame.data);
            handleFrame(frame);
        }
        else if (readSize == 0) {
            throw std::runtime_error("CAN socket reporting end of file");
        }
        else {
            throw std::runtime_error("Unexpected CAN read size: " + std::to_string(readSize));
        }
    }
    if (fd.revents & (POLLERR | POLLHUP)) {
        throw std::runtime_error("CAN socket unexpectedly closed");
    }
#endif
}

#ifdef __linux__

void CANTransport::openSocketCAN(const std::string &ifName, bool forceNoCanFd) {
    int ifIndex = if_nametoindex(ifName.c_str());
    if (!ifIndex) {
        throw std::system_error(errno, std::generic_category(), "CAN interface " + ifName);
    }

    // Open socket
    if ((socketFd = socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW)) < 0) {
        throw std::system_error(errno, std::generic_category(), "CAN socket");
    }

    // Set transmit timeout
    // See comment above constant, but this allows the transmit to rate limit the caller to stay within the bus
    // bandwidth, while also setting a max waiting in the event that the CAN bus completely breaks and stops
    // transmitting
    struct timeval tx_timeout;
    tx_timeout.tv_sec = MAX_BLOCKING_TIME_MS / 1000;
    tx_timeout.tv_usec = MAX_BLOCKING_TIME_MS * 1000;
    if (setsockopt(socketFd, SOL_SOCKET, SO_SNDTIMEO, &tx_timeout, sizeof(tx_timeout))) {
        close(socketFd);
        socketFd = -1;
        throw std::system_error(errno, std::generic_category(), "CAN setsockopt(SO_SNDTIMEO)");
    }

    // Try to enable CAN FD unless it's forced off
    if (!forceNoCanFd) {
        // Create MTU query
        struct ifreq ifr;
        ifr.ifr_ifindex = ifIndex;
        if (!if_indextoname(ifIndex, ifr.ifr_name)) {
            close(socketFd);
            socketFd = -1;
            throw std::system_error(errno, std::generic_category(), "CAN if_indextoname");
        }
        ifr.ifr_name[IFNAMSIZ - 1] = '\0';

        // Query MTU to see if we have CAN FD support
        if (ioctl(socketFd, SIOCGIFMTU, &ifr) < 0) {
            close(socketFd);
            socketFd = -1;
            throw std::system_error(errno, std::generic_category(), "CAN ioctl(SIOCGIFMTU)");
        }

        // If so, enable it on the socket
        if (ifr.ifr_mtu > 0 && ((size_t) ifr.ifr_mtu) >= CANFD_MTU) {
            useCanFd = true;

            int enableCanFd = 1;
            if (setsockopt(socketFd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enableCanFd, sizeof(enableCanFd))) {
                close(socketFd);
                socketFd = -1;
                throw std::system_error(errno, std::generic_category(),
                                        "CAN setsockopt(SOL_CAN_RAW, CAN_RAW_FD_FRAMES)");
            }
        }
    }

    // Bind to requested interface
    struct sockaddr_can addr = {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifIndex;

    if (bind(socketFd, (struct sockaddr *) &addr, sizeof(addr)) < 0) {
        close(socketFd);
        socketFd = -1;
        throw std::system_error(errno, std::generic_category(), "CAN bind");
    }
}

bool CANTransport::transmitSocketCAN(const CANFrame &frame) noexcept {
    if (!frame.fd) {
        struct can_frame cf = {};
        cf.can_id = frame.id;
        cf.can_dlc = frame.len;
        std::copy_n(frame.data, frame.len, cf.data);

        return write(socketFd, &cf, sizeof(cf)) == sizeof(cf);
    }
    else {
        struct canfd_frame cf = {};
        cf.can_id = frame.id;
        cf.flags = (frame.brs ? CANFD_BRS : 0);
        cf.len = frame.len;
        std::copy_n(frame.data, frame.len, cf.data);

        return write(socketFd, &cf, sizeof(cf)) == sizeof(cf);
    }
}

#else

void CANTransport::openSocketCAN(const std::string &ifName, bool forceNoCanFd) {
    (void) forceNoCanFd;
    throw std::runtime_error("No CAN bus named '" + ifName +
                             "'. SocketCAN is Linux only; bring an adapter up with `canmore-can up` (see "
                             "`canmore-can list`) or give a gsusb:, slcan: or cannelloni: spec");
}

bool CANTransport::transmitSocketCAN(const CANFrame &frame) noexcept {
    (void) frame;
    return false;
}

#endif
