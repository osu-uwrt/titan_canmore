#include "CANBus.hpp"
#include "canmore_cpp/Cannelloni.hpp"
#include "canmore_cpp/FdCompat.hpp"

#include <chrono>
#include <netdb.h>
#include <poll.h>
#include <string.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

using namespace Canmore;

#define CANNELLONI_VERSION 2
#define CANNELLONI_OP_DATA 0
#define CANNELLONI_HEADER_LEN 5
#define CANNELLONI_FD_FRAME 0x80
#define CANNELLONI_FD_BRS 0x01

// Hubs drop peers after 10s of silence
#define KEEPALIVE_INTERVAL_MS 1000

// ========================================
// Framing
// ========================================

std::vector<uint8_t> Cannelloni::encode(const CANFrame *frames, size_t count, uint8_t seq) {
    std::vector<uint8_t> packet = { CANNELLONI_VERSION, CANNELLONI_OP_DATA, seq, (uint8_t) (count >> 8),
                                    (uint8_t) count };

    for (size_t i = 0; i < count; i++) {
        const CANFrame &frame = frames[i];
        packet.push_back(frame.id >> 24);
        packet.push_back(frame.id >> 16);
        packet.push_back(frame.id >> 8);
        packet.push_back(frame.id);

        if (frame.fd) {
            packet.push_back(frame.len | CANNELLONI_FD_FRAME);
            packet.push_back(frame.brs ? CANNELLONI_FD_BRS : 0);
        }
        else {
            packet.push_back(frame.len);
        }

        if (!(frame.id & CAN_RTR_FLAG))
            packet.insert(packet.end(), frame.data, frame.data + frame.len);
    }

    return packet;
}

bool Cannelloni::decode(const uint8_t *data, size_t len, std::vector<CANFrame> &frames) {
    if (len < CANNELLONI_HEADER_LEN || data[0] != CANNELLONI_VERSION || data[1] != CANNELLONI_OP_DATA)
        return false;

    size_t count = ((size_t) data[3] << 8) | data[4];
    size_t at = CANNELLONI_HEADER_LEN;

    for (size_t i = 0; i < count; i++) {
        if (at + 5 > len)
            return false;

        CANFrame frame;
        frame.id =
            ((canid_t) data[at] << 24) | ((canid_t) data[at + 1] << 16) | ((canid_t) data[at + 2] << 8) | data[at + 3];
        uint8_t lenByte = data[at + 4];
        at += 5;

        frame.fd = (lenByte & CANNELLONI_FD_FRAME) != 0;
        frame.len = lenByte & ~CANNELLONI_FD_FRAME;
        if (frame.fd) {
            if (at + 1 > len)
                return false;
            frame.brs = (data[at++] & CANNELLONI_FD_BRS) != 0;
        }
        if (frame.len > (frame.fd ? CANFD_MAX_DLEN : CAN_MAX_DLEN))
            return false;

        // Like cannelloni itself, no data follows a remote frame
        if (!(frame.id & CAN_RTR_FLAG)) {
            if (at + frame.len > len)
                return false;
            memcpy(frame.data, data + at, frame.len);
            at += frame.len;
        }

        if (!(frame.id & CAN_ERR_FLAG))
            frames.push_back(frame);
    }

    return true;
}

// ========================================
// Bus
// ========================================

namespace {

class CannelloniBus : public CANBus {
public:
    CannelloniBus(const CANSpec &spec): target(spec.target), sockFd(-1), stopFd(-1), seq(0) {
        rate = spec.rate;

        size_t colon = target.rfind(':');
        std::string host = target.substr(0, colon);
        std::string port = target.substr(colon + 1);

        struct addrinfo hints = {};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_DGRAM;
        struct addrinfo *res;
        int rc = getaddrinfo(host.c_str(), port.c_str(), &hints, &res);
        if (rc != 0) {
            throw std::runtime_error("cannelloni " + target + ": " + gai_strerror(rc));
        }

        // Connected, so we only hear from the hub and get told if it isn't there
        sockFd = FdCompat::openSocket(res->ai_family, SOCK_DGRAM, 0, false);
        if (sockFd < 0 || connect(sockFd, res->ai_addr, res->ai_addrlen) < 0) {
            int err = errno;
            freeaddrinfo(res);
            if (sockFd >= 0)
                close(sockFd);
            throw std::system_error(err, std::generic_category(), "cannelloni " + target);
        }
        freeaddrinfo(res);

        stopFd = FdCompat::createEvent();
        sendKeepalive();
        thread = std::thread(&CannelloniBus::rxThread, this);
    }

    ~CannelloniBus() {
        FdCompat::notifyEvent(stopFd);
        thread.join();
        close(stopFd);
        close(sockFd);
    }

    std::string describe() const override {
        // No rate here just means classic CAN, cannelloni has no bitrate of its own
        return "cannelloni " + target + " (" + (rate.known() ? rate.str() : "classic") + ")";
    }

protected:
    bool send(const CANFrame &frame) noexcept override {
        std::unique_lock<std::mutex> guard(txLock);
        auto packet = Cannelloni::encode(&frame, 1, seq++);
        lastSend = std::chrono::steady_clock::now();
        return ::send(sockFd, packet.data(), packet.size(), 0) == (ssize_t) packet.size();
    }

private:
    std::string target;
    int sockFd;
    int stopFd;
    std::mutex txLock;
    uint8_t seq;
    std::chrono::steady_clock::time_point lastSend;
    std::thread thread;

    void sendKeepalive() {
        std::unique_lock<std::mutex> guard(txLock);
        auto packet = Cannelloni::encode(nullptr, 0, seq++);
        lastSend = std::chrono::steady_clock::now();
        ::send(sockFd, packet.data(), packet.size(), 0);
    }

    void rxThread() {
        struct pollfd fds[2] = { { .fd = sockFd, .events = POLLIN, .revents = 0 },
                                 { .fd = stopFd, .events = POLLIN, .revents = 0 } };
        std::vector<uint8_t> buf(65536);
        std::vector<CANFrame> frames;

        while (true) {
            int rc = poll(fds, 2, KEEPALIVE_INTERVAL_MS);
            if (rc < 0 && errno != EINTR)
                break;
            if (fds[1].revents)
                break;

            // Only frames we send count as hearing from us, so keep alive even on a busy bus
            bool idle;
            {
                std::unique_lock<std::mutex> guard(txLock);
                idle = std::chrono::steady_clock::now() - lastSend >= std::chrono::milliseconds(KEEPALIVE_INTERVAL_MS);
            }
            if (idle)
                sendKeepalive();

            if (fds[0].revents & POLLIN) {
                ssize_t len = recv(sockFd, buf.data(), buf.size(), 0);
                // ECONNREFUSED just means the hub isn't up (yet), keep trying
                if (len <= 0)
                    continue;

                frames.clear();
                Cannelloni::decode(buf.data(), len, frames);
                for (auto &frame : frames) {
                    receive(frame);
                }
            }
        }
    }
};

}  // namespace

std::shared_ptr<CANBus> Canmore::openCannelloniBus(const CANSpec &spec) {
    return std::make_shared<CannelloniBus>(spec);
}
