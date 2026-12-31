#include "CANBus.hpp"
#include "canmore_cpp/FdCompat.hpp"

#include "canmore/msg_encoding.h"

#include <fcntl.h>
#include <map>
#include <poll.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

using namespace Canmore;

// slcan as CANable 2's firmware (normaldotcom/canable2-fw) speaks it:
//   O open, C close, S<n> nominal rate, Y<n> data rate (2 or 5 Mbit/s), M1 silent (listen-only), M0 normal
//   t/T classic, r/R remote, d/D CAN FD, b/B CAN FD with BRS (upper case = extended id), then the id in hex (3 or 8
//   digits), the DLC code (one hex digit) and the data in hex, ended by \r
// It sends nothing back for commands, but other slcan firmware answers \r or \a, so those are skipped

namespace {

const std::map<uint32_t, char> nominalCodes = {
    { 10000, '0' },  { 20000, '1' },  { 50000, '2' },  { 100000, '3' },  { 125000, '4' },
    { 250000, '5' }, { 500000, '6' }, { 750000, '7' }, { 1000000, '8' }, { 83333, '9' },
};

const std::map<uint32_t, char> dataCodes = {
    { 2000000, '2' },
    { 5000000, '5' },
};

int hexValue(char c) {
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

const char hexDigits[] = "0123456789ABCDEF";

class SlcanBus : public CANAdapterBus {
public:
    SlcanBus(const CANSpec &spec): path(spec.target), fd(-1), stopFd(-1) {
        // Non-blocking open so a missing carrier doesn't hang it, then blocking from here on
        fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            throw std::system_error(errno, std::generic_category(), "slcan " + path);
        }

        struct termios tio;
        if (tcgetattr(fd, &tio) < 0) {
            int err = errno;
            close(fd);
            throw std::system_error(err, std::generic_category(), "slcan " + path + " (not a serial port?)");
        }
        cfmakeraw(&tio);
        cfsetspeed(&tio, B115200);
        tio.c_cflag |= CLOCAL | CREAD;
        tcsetattr(fd, TCSANOW, &tio);
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) & ~O_NONBLOCK);
        tcflush(fd, TCIOFLUSH);

        stopFd = FdCompat::createEvent();
        thread = std::thread(&SlcanBus::rxThread, this);

        try {
            startBus(spec.rate);
        } catch (...) {
            shutdown();
            throw;
        }
    }

    ~SlcanBus() {
        stop();
        shutdown();
    }

    std::string describe() const override { return "slcan " + path + " (" + rate.str() + ")"; }

protected:
    void start(const CANBitrate &rate, bool listenOnly) override {
        auto nominal = nominalCodes.find(rate.nominal);
        if (nominal == nominalCodes.end())
            throw std::invalid_argument("slcan can't do a " + rate.str() + " nominal rate");

        std::string cmds = "C\r";
        cmds += std::string("S") + nominal->second + "\r";
        if (rate.fd()) {
            auto data = dataCodes.find(rate.data);
            if (data == dataCodes.end())
                throw std::invalid_argument("slcan can only do 2M or 5M data rates, not " + rate.str());
            cmds += std::string("Y") + data->second + "\r";
        }
        cmds += (listenOnly ? "M1\r" : "M0\r");
        cmds += "O\r";

        if (!writeAll(cmds))
            throw std::system_error(errno, std::generic_category(), "slcan write " + path);
    }

    void stop() noexcept override { writeAll("C\r"); }

    bool send(const CANFrame &frame) noexcept override {
        bool ext = (frame.id & CAN_EFF_FLAG) != 0;
        bool rtr = (frame.id & CAN_RTR_FLAG) != 0;

        char cmd;
        if (frame.fd)
            cmd = (frame.brs ? 'b' : 'd');
        else
            cmd = (rtr ? 'r' : 't');
        if (ext)
            cmd -= 32;

        std::string line(1, cmd);
        canid_t id = frame.id & (ext ? CAN_EFF_MASK : CAN_SFF_MASK);
        for (int i = (ext ? 7 : 2); i >= 0; i--) {
            line += hexDigits[(id >> (4 * i)) & 0xF];
        }

        line += hexDigits[(frame.fd ? canmore_fd_len2dlc(frame.len) : frame.len) & 0xF];
        if (!rtr || frame.fd) {
            for (size_t i = 0; i < frame.len; i++) {
                line += hexDigits[frame.data[i] >> 4];
                line += hexDigits[frame.data[i] & 0xF];
            }
        }
        line += '\r';

        return writeAll(line);
    }

private:
    std::string path;
    int fd;
    int stopFd;
    std::mutex txLock;
    std::thread thread;

    bool writeAll(const std::string &data) noexcept {
        std::unique_lock<std::mutex> guard(txLock);
        size_t done = 0;
        while (done < data.size()) {
            ssize_t rc = write(fd, data.data() + done, data.size() - done);
            if (rc < 0 && errno == EINTR)
                continue;
            if (rc <= 0)
                return false;
            done += rc;
        }
        return true;
    }

    void shutdown() {
        FdCompat::notifyEvent(stopFd);
        thread.join();
        close(stopFd);
        close(fd);
    }

    void parseLine(const std::string &line) {
        if (line.empty())
            return;

        char cmd = line[0];
        bool ext = (cmd >= 'A' && cmd <= 'Z');
        char lower = (ext ? cmd + 32 : cmd);
        if (lower != 't' && lower != 'r' && lower != 'd' && lower != 'b')
            return;

        CANFrame frame;
        frame.fd = (lower == 'd' || lower == 'b');
        frame.brs = (lower == 'b');

        size_t idLen = (ext ? 8 : 3);
        if (line.size() < 1 + idLen + 1)
            return;

        canid_t id = 0;
        for (size_t i = 1; i <= idLen; i++) {
            int v = hexValue(line[i]);
            if (v < 0)
                return;
            id = (id << 4) | v;
        }
        frame.id = id | (ext ? CAN_EFF_FLAG : 0) | (lower == 'r' ? CAN_RTR_FLAG : 0);

        int dlc = hexValue(line[1 + idLen]);
        if (dlc < 0)
            return;
        frame.len = (frame.fd ? canmore_fd_dlc2len(dlc) : std::min(dlc, CAN_MAX_DLEN));

        if (lower != 'r') {
            size_t at = 2 + idLen;
            if (line.size() < at + 2 * frame.len)
                return;
            for (size_t i = 0; i < frame.len; i++) {
                int hi = hexValue(line[at + 2 * i]);
                int lo = hexValue(line[at + 2 * i + 1]);
                if (hi < 0 || lo < 0)
                    return;
                frame.data[i] = (hi << 4) | lo;
            }
        }

        receive(frame);
    }

    void rxThread() {
        struct pollfd fds[2] = { { .fd = fd, .events = POLLIN, .revents = 0 },
                                 { .fd = stopFd, .events = POLLIN, .revents = 0 } };
        std::string line;
        char buf[512];

        while (true) {
            int rc = poll(fds, 2, -1);
            if (rc < 0 && errno != EINTR)
                break;
            if (fds[1].revents)
                break;
            if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL))
                break;

            if (fds[0].revents & POLLIN) {
                ssize_t len = read(fd, buf, sizeof(buf));
                if (len <= 0)
                    continue;

                for (ssize_t i = 0; i < len; i++) {
                    if (buf[i] == '\r' || buf[i] == '\n' || buf[i] == '\a') {
                        parseLine(line);
                        line.clear();
                    }
                    else if (line.size() < 256) {
                        line += buf[i];
                    }
                }
            }
        }
    }
};

}  // namespace

std::shared_ptr<CANBus> Canmore::openSlcanBus(const CANSpec &spec) {
    return std::make_shared<SlcanBus>(spec);
}
