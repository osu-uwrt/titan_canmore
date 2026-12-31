#include "CANBus.hpp"

#include "canmore/msg_encoding.h"

#include <chrono>
#include <string.h>
#include <thread>

#ifdef CANMORE_HAS_LIBUSB
#include <libusb.h>
#endif

using namespace Canmore;

#ifdef CANMORE_HAS_LIBUSB

// gs_usb (candleLight) protocol, as Linux's drivers/net/can/usb/gs_usb.c speaks it

#define GS_USB_BREQ_HOST_FORMAT 0
#define GS_USB_BREQ_BITTIMING 1
#define GS_USB_BREQ_MODE 2
#define GS_USB_BREQ_BT_CONST 4
#define GS_USB_BREQ_DEVICE_CONFIG 5
#define GS_USB_BREQ_DATA_BITTIMING 10
#define GS_USB_BREQ_BT_CONST_EXT 11

#define GS_CAN_MODE_RESET 0
#define GS_CAN_MODE_START 1

#define GS_CAN_MODE_LISTEN_ONLY (1 << 0)
#define GS_CAN_MODE_FD (1 << 8)

#define GS_CAN_FEATURE_LISTEN_ONLY (1 << 0)
#define GS_CAN_FEATURE_FD (1 << 8)
#define GS_CAN_FEATURE_BT_CONST_EXT (1 << 10)

#define GS_CAN_FLAG_FD (1 << 1)
#define GS_CAN_FLAG_BRS (1 << 2)

#define GS_HOST_FRAME_ECHO_ID_RX 0xFFFFFFFF
#define GS_HOST_FRAME_HEADER 12
#define GS_MAX_TX 10

#define USB_OUT_VENDOR_ITF (LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE)
#define USB_IN_VENDOR_ITF (LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE)
#define USB_TIMEOUT_MS 1000

// Sample point for both phases, to match the boards' MCP2517FD driver (about 80%)
#define SAMPLE_POINT_PERMILLE 800

namespace {

// Linux's gs_usb table
const uint16_t gsUsbIds[][2] = {
    { 0x1d50, 0x606f }, { 0x1209, 0x2323 }, { 0x1cd2, 0x606f },
    { 0x16d0, 0x10b8 }, { 0x16d0, 0x0f30 }, { 0x1209, 0xca01 },
};

void putLE32(uint8_t *buf, uint32_t val) {
    buf[0] = val;
    buf[1] = val >> 8;
    buf[2] = val >> 16;
    buf[3] = val >> 24;
}

uint32_t getLE32(const uint8_t *buf) {
    return buf[0] | ((uint32_t) buf[1] << 8) | ((uint32_t) buf[2] << 16) | ((uint32_t) buf[3] << 24);
}

struct BtConst {
    uint32_t tseg1Min, tseg1Max, tseg2Min, tseg2Max, sjwMax, brpMin, brpMax, brpInc;
};

struct BitTiming {
    uint32_t propSeg, phaseSeg1, phaseSeg2, sjw, brp;
};

// Picks the timing closest to the sample point that hits the rate exactly, preferring more time quanta
BitTiming calcBitTiming(uint32_t fclk, uint32_t rate, const BtConst &c) {
    bool found = false;
    BitTiming best = {};
    uint32_t bestErr = UINT32_MAX;

    for (uint32_t brp = std::max<uint32_t>(c.brpMin, 1); brp <= c.brpMax; brp += std::max<uint32_t>(c.brpInc, 1)) {
        if (fclk % (brp * rate) != 0)
            continue;
        uint32_t tq = fclk / (brp * rate);
        if (tq < 1 + c.tseg1Min + c.tseg2Min || tq > 1 + c.tseg1Max + c.tseg2Max)
            continue;

        uint32_t tseg2 = tq - (tq * SAMPLE_POINT_PERMILLE + 500) / 1000;
        tseg2 = std::min(std::max(tseg2, c.tseg2Min), c.tseg2Max);
        uint32_t tseg1 = tq - 1 - tseg2;
        if (tseg1 < c.tseg1Min || tseg1 > c.tseg1Max)
            continue;

        uint32_t sp = 1000 * (1 + tseg1) / tq;
        uint32_t err = (sp > SAMPLE_POINT_PERMILLE ? sp - SAMPLE_POINT_PERMILLE : SAMPLE_POINT_PERMILLE - sp);
        if (!found || err < bestErr) {
            found = true;
            bestErr = err;
            best.propSeg = tseg1 / 2;
            best.phaseSeg1 = tseg1 - best.propSeg;
            best.phaseSeg2 = tseg2;
            best.sjw = std::min(tseg2, c.sjwMax);
            best.brp = brp;
        }
    }

    if (!found)
        throw std::runtime_error("gs_usb adapter can't do " + std::to_string(rate) + " bit/s from a " +
                                 std::to_string(fclk) + " Hz clock");
    return best;
}

class GsUsbBus : public CANAdapterBus {
public:
    GsUsbBus(const CANSpec &spec): channel(spec.channel), ctx(NULL), handle(NULL), running(true), txFree(GS_MAX_TX) {
        for (int i = 0; i < GS_MAX_TX; i++)
            txSlots[i] = false;

        int rc = libusb_init(&ctx);
        if (rc != 0)
            throw std::runtime_error(std::string("libusb_init: ") + libusb_error_name(rc));

        try {
            openDevice(spec.target);
            setup();
        } catch (...) {
            closeDevice();
            throw;
        }

        thread = std::thread(&GsUsbBus::rxThread, this);

        try {
            startBus(spec.rate);
        } catch (...) {
            running = false;
            thread.join();
            closeDevice();
            throw;
        }
    }

    ~GsUsbBus() {
        stop();
        running = false;
        thread.join();
        closeDevice();
    }

    std::string describe() const override {
        return "gs_usb " + serial + (channel ? "#" + std::to_string(channel) : "") + " (" + rate.str() + ")";
    }

protected:
    void start(const CANBitrate &rate, bool listenOnly) override {
        if (listenOnly && !(feature & GS_CAN_FEATURE_LISTEN_ONLY))
            throw std::runtime_error("gs_usb adapter " + serial + " has no listen-only mode, so give a rate");
        if (rate.fd() && !(feature & GS_CAN_FEATURE_FD))
            throw std::runtime_error("gs_usb adapter " + serial + " has no CAN FD (flash candleLight FD firmware)");

        setMode(GS_CAN_MODE_RESET, 0);

        BitTiming nominal = calcBitTiming(fclk, rate.nominal, btConst);
        sendTiming(GS_USB_BREQ_BITTIMING, nominal);
        if (rate.fd()) {
            BitTiming data = calcBitTiming(fclk, rate.data, dataBtConst);
            sendTiming(GS_USB_BREQ_DATA_BITTIMING, data);
        }

        uint32_t flags = (listenOnly ? GS_CAN_MODE_LISTEN_ONLY : 0) | (rate.fd() ? GS_CAN_MODE_FD : 0);
        setMode(GS_CAN_MODE_START, flags);
        fdMode = rate.fd();
    }

    void stop() noexcept override {
        try {
            setMode(GS_CAN_MODE_RESET, 0);
        } catch (std::exception &) {
        }

        // Nothing comes back for frames in flight once it's reset
        std::unique_lock<std::mutex> guard(txLock);
        for (int i = 0; i < GS_MAX_TX; i++)
            txSlots[i] = false;
        txFree = GS_MAX_TX;
        txNotify.notify_all();
    }

    bool send(const CANFrame &frame) noexcept override {
        int slot = -1;
        {
            std::unique_lock<std::mutex> guard(txLock);
            if (!txNotify.wait_for(guard, std::chrono::milliseconds(MAX_BLOCKING_TIME_MS),
                                   [this] { return txFree > 0; })) {
                return false;
            }
            for (int i = 0; i < GS_MAX_TX; i++) {
                if (!txSlots[i]) {
                    slot = i;
                    break;
                }
            }
            txSlots[slot] = true;
            txFree--;
        }

        uint8_t buf[GS_HOST_FRAME_HEADER + CANFD_MAX_DLEN] = {};
        putLE32(buf, slot);
        putLE32(buf + 4, frame.id);
        buf[8] = (frame.fd ? canmore_fd_len2dlc(frame.len) : frame.len);
        buf[9] = channel;
        buf[10] = (frame.fd ? GS_CAN_FLAG_FD | (frame.brs ? GS_CAN_FLAG_BRS : 0) : 0);
        memcpy(buf + GS_HOST_FRAME_HEADER, frame.data, frame.len);

        // Sized by the mode, like Linux: every frame takes the CAN FD layout once FD is on
        int len = GS_HOST_FRAME_HEADER + (fdMode ? CANFD_MAX_DLEN : CAN_MAX_DLEN);
        int transferred = 0;
        int rc = libusb_bulk_transfer(handle, epOut, buf, len, &transferred, MAX_BLOCKING_TIME_MS);
        if (rc != 0 || transferred != len) {
            freeSlot(slot);
            return false;
        }
        return true;
    }

private:
    int channel;
    libusb_context *ctx;
    libusb_device_handle *handle;
    int interfaceNum = 0;
    uint8_t epIn = 0, epOut = 0;
    std::string serial;

    uint32_t feature = 0;
    uint32_t fclk = 0;
    BtConst btConst = {}, dataBtConst = {};
    std::atomic<bool> fdMode = false;

    std::atomic<bool> running;
    std::thread thread;

    std::mutex txLock;
    std::condition_variable txNotify;
    bool txSlots[GS_MAX_TX];
    int txFree;

    void freeSlot(uint32_t slot) {
        std::unique_lock<std::mutex> guard(txLock);
        if (slot < GS_MAX_TX && txSlots[slot]) {
            txSlots[slot] = false;
            txFree++;
            txNotify.notify_all();
        }
    }

    void openDevice(const std::string &wantSerial) {
        libusb_device **list;
        ssize_t count = libusb_get_device_list(ctx, &list);
        if (count < 0)
            throw std::runtime_error(std::string("libusb_get_device_list: ") + libusb_error_name(count));

        std::vector<std::string> seen;
        for (ssize_t i = 0; i < count && !handle; i++) {
            struct libusb_device_descriptor desc;
            if (libusb_get_device_descriptor(list[i], &desc) != 0)
                continue;

            bool match = false;
            for (auto &id : gsUsbIds) {
                if (desc.idVendor == id[0] && desc.idProduct == id[1])
                    match = true;
            }
            if (!match)
                continue;

            libusb_device_handle *h;
            if (libusb_open(list[i], &h) != 0)
                continue;

            char serialBuf[128] = {};
            if (desc.iSerialNumber)
                libusb_get_string_descriptor_ascii(h, desc.iSerialNumber, (unsigned char *) serialBuf,
                                                   sizeof(serialBuf));
            seen.push_back(serialBuf);

            if (wantSerial.empty() || wantSerial == serialBuf) {
                handle = h;
                serial = serialBuf;
                findEndpoints(list[i]);
            }
            else {
                libusb_close(h);
            }
        }
        libusb_free_device_list(list, 1);

        if (!handle) {
            std::string msg = "No gs_usb adapter" + (wantSerial.empty() ? "" : " with serial " + wantSerial) + " found";
            if (!seen.empty()) {
                msg += " (found:";
                for (auto &s : seen)
                    msg += " " + s;
                msg += ")";
            }
            throw std::runtime_error(msg);
        }

#ifdef __linux__
        // The kernel's gs_usb driver makes it a SocketCAN interface, which is the normal way to use it on Linux
        if (libusb_kernel_driver_active(handle, interfaceNum) == 1) {
            const char *detach = getenv("CANMORE_GSUSB_DETACH");
            if (!detach || strcmp(detach, "1") != 0)
                throw std::runtime_error("gs_usb adapter " + serial +
                                         " is a SocketCAN interface (use its canN), or set CANMORE_GSUSB_DETACH=1 to "
                                         "take it from the kernel driver");
            int rc = libusb_detach_kernel_driver(handle, interfaceNum);
            if (rc != 0)
                throw std::runtime_error(std::string("libusb_detach_kernel_driver: ") + libusb_error_name(rc));
        }
#endif

        int rc = libusb_claim_interface(handle, interfaceNum);
        if (rc != 0)
            throw std::runtime_error("gs_usb adapter " + serial + ": " + libusb_error_name(rc) +
                                     (rc == LIBUSB_ERROR_BUSY ? " (is another program using it?)" : ""));
    }

    void findEndpoints(libusb_device *dev) {
        struct libusb_config_descriptor *config;
        if (libusb_get_active_config_descriptor(dev, &config) != 0)
            throw std::runtime_error("gs_usb: can't read the config descriptor");

        const struct libusb_interface_descriptor *itf = &config->interface[0].altsetting[0];
        interfaceNum = itf->bInterfaceNumber;
        for (int i = 0; i < itf->bNumEndpoints; i++) {
            const struct libusb_endpoint_descriptor *ep = &itf->endpoint[i];
            if ((ep->bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) != LIBUSB_TRANSFER_TYPE_BULK)
                continue;
            if ((ep->bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) == LIBUSB_ENDPOINT_IN) {
                if (!epIn)
                    epIn = ep->bEndpointAddress;
            }
            else if (!epOut) {
                epOut = ep->bEndpointAddress;
            }
        }
        libusb_free_config_descriptor(config);

        if (!epIn || !epOut)
            throw std::runtime_error("gs_usb: no bulk endpoints");
    }

    void closeDevice() {
        if (handle) {
            libusb_release_interface(handle, interfaceNum);
            libusb_close(handle);
            handle = NULL;
        }
        if (ctx) {
            libusb_exit(ctx);
            ctx = NULL;
        }
    }

    void control(uint8_t type, uint8_t req, uint16_t value, uint16_t index, uint8_t *buf, uint16_t len) {
        int rc = libusb_control_transfer(handle, type, req, value, index, buf, len, USB_TIMEOUT_MS);
        if (rc != len)
            throw std::runtime_error("gs_usb request " + std::to_string(req) +
                                     " failed: " + (rc < 0 ? libusb_error_name(rc) : "short transfer"));
    }

    BtConst readBtConst(const uint8_t *buf) {
        return { getLE32(buf),      getLE32(buf + 4),  getLE32(buf + 8),  getLE32(buf + 12),
                 getLE32(buf + 16), getLE32(buf + 20), getLE32(buf + 24), getLE32(buf + 28) };
    }

    void setup() {
        uint8_t hostFormat[4];
        putLE32(hostFormat, 0x0000beef);
        control(USB_OUT_VENDOR_ITF, GS_USB_BREQ_HOST_FORMAT, 1, interfaceNum, hostFormat, sizeof(hostFormat));

        uint8_t devConfig[12];
        control(USB_IN_VENDOR_ITF, GS_USB_BREQ_DEVICE_CONFIG, 1, interfaceNum, devConfig, sizeof(devConfig));
        int channels = devConfig[3] + 1;
        if (channel >= channels)
            throw std::runtime_error("gs_usb adapter " + serial + " has " + std::to_string(channels) +
                                     " channel(s), no #" + std::to_string(channel));

        uint8_t bt[40];
        control(USB_IN_VENDOR_ITF, GS_USB_BREQ_BT_CONST, channel, 0, bt, sizeof(bt));
        feature = getLE32(bt);
        fclk = getLE32(bt + 4);
        btConst = readBtConst(bt + 8);
        dataBtConst = btConst;

        if ((feature & GS_CAN_FEATURE_FD) && (feature & GS_CAN_FEATURE_BT_CONST_EXT)) {
            uint8_t btExt[72];
            control(USB_IN_VENDOR_ITF, GS_USB_BREQ_BT_CONST_EXT, channel, 0, btExt, sizeof(btExt));
            dataBtConst = readBtConst(btExt + 40);
        }
    }

    void setMode(uint32_t mode, uint32_t flags) {
        uint8_t buf[8];
        putLE32(buf, mode);
        putLE32(buf + 4, flags);
        control(USB_OUT_VENDOR_ITF, GS_USB_BREQ_MODE, channel, 0, buf, sizeof(buf));
    }

    void sendTiming(uint8_t req, const BitTiming &t) {
        uint8_t buf[20];
        putLE32(buf, t.propSeg);
        putLE32(buf + 4, t.phaseSeg1);
        putLE32(buf + 8, t.phaseSeg2);
        putLE32(buf + 12, t.sjw);
        putLE32(buf + 16, t.brp);
        control(USB_OUT_VENDOR_ITF, req, channel, 0, buf, sizeof(buf));
    }

    void rxThread() {
        uint8_t buf[512];
        while (running) {
            int transferred = 0;
            int rc = libusb_bulk_transfer(handle, epIn, buf, sizeof(buf), &transferred, 100);
            if (rc == LIBUSB_ERROR_TIMEOUT)
                continue;
            if (rc != 0) {
                // Unplugged: nothing more will come, but leave the bus up so senders just fail
                if (rc == LIBUSB_ERROR_NO_DEVICE)
                    break;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            if (transferred < GS_HOST_FRAME_HEADER)
                continue;

            uint32_t echoId = getLE32(buf);
            if (echoId != GS_HOST_FRAME_ECHO_ID_RX) {
                freeSlot(echoId);
                continue;
            }
            if (buf[9] != channel)
                continue;

            CANFrame frame;
            frame.id = getLE32(buf + 4);
            frame.fd = (buf[10] & GS_CAN_FLAG_FD) != 0;
            frame.brs = (buf[10] & GS_CAN_FLAG_BRS) != 0;
            frame.len = (frame.fd ? canmore_fd_dlc2len(buf[8] & 0xF) : std::min<uint8_t>(buf[8], CAN_MAX_DLEN));
            if (transferred < GS_HOST_FRAME_HEADER + frame.len)
                continue;
            memcpy(frame.data, buf + GS_HOST_FRAME_HEADER, frame.len);

            receive(frame);
        }
    }
};

}  // namespace

std::shared_ptr<CANBus> Canmore::openGsUsbBus(const CANSpec &spec) {
    return std::make_shared<GsUsbBus>(spec);
}

#else

std::shared_ptr<CANBus> Canmore::openGsUsbBus(const CANSpec &spec) {
    (void) spec;
    throw std::runtime_error("canmore_cpp was built without libusb, so there's no gs_usb support");
}

#endif
