#include "CANBus.hpp"

#include "canmore_cpp/CANRegistry.hpp"
#include "canmore_cpp/FdCompat.hpp"

#include "canmore/protocol.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <dirent.h>
#include <fstream>
#include <map>
#include <net/if.h>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <sys/stat.h>
#include <unistd.h>

using namespace Canmore;

// ========================================
// Bitrates and specs
// ========================================

static uint32_t parseRate(const std::string &str) {
    size_t end;
    double value;
    try {
        value = std::stod(str, &end);
    } catch (std::exception &) {
        throw std::invalid_argument("Invalid CAN bitrate: " + str);
    }

    std::string suffix = str.substr(end);
    if (suffix == "k" || suffix == "K")
        value *= 1000;
    else if (suffix == "M" || suffix == "m")
        value *= 1000000;
    else if (!suffix.empty())
        throw std::invalid_argument("Invalid CAN bitrate: " + str);

    if (value < 1000 || value > 10000000)
        throw std::invalid_argument("CAN bitrate out of range: " + str);
    return (uint32_t) value;
}

static std::string rateStr(uint32_t rate) {
    if (rate % 1000000 == 0)
        return std::to_string(rate / 1000000) + "M";
    else if (rate % 1000 == 0)
        return std::to_string(rate / 1000) + "k";
    else
        return std::to_string(rate);
}

std::string CANBitrate::str() const {
    if (!known())
        return "auto";
    return rateStr(nominal) + (fd() ? "/" + rateStr(data) : "");
}

CANBitrate CANBitrate::parse(const std::string &str) {
    CANBitrate rate;
    size_t slash = str.find('/');
    rate.nominal = parseRate(str.substr(0, slash));
    if (slash != std::string::npos)
        rate.data = parseRate(str.substr(slash + 1));
    return rate;
}

std::string CANSpec::str() const {
    std::string spec = backend + ":" + target;
    if (backend == "gsusb" && channel != 0)
        spec += "#" + std::to_string(channel);
    if (rate.known())
        spec += "@" + rate.str();
    return spec;
}

// If the system has a network interface with this name, which a registry entry must never stand in for
static bool isRealInterface(const std::string &name) {
#ifdef __linux__
    return if_nametoindex(name.c_str()) != 0;
#else
    (void) name;
    return false;
#endif
}

CANSpec CANSpec::parse(const std::string &fullSpec) {
    // +fd asks for CAN FD frames. Without it, CAN FD buses still get classic frames, since titan_firmware's boards
    // only take classic CANmore frames (8 byte msg fifo, bootloader without multiword)
    std::string specStr = fullSpec;
    bool fdTx = false;
    if (specStr.size() > 3 && specStr.compare(specStr.size() - 3, 3, "+fd") == 0) {
        fdTx = true;
        specStr = specStr.substr(0, specStr.size() - 3);
    }

    if (specStr.empty())
        throw std::invalid_argument("Empty CAN spec");

    // Names from canmore_can up are cannelloni hubs on localhost. Real interfaces win, so a stale entry can't take can0
    CANRegistry::Entry entry;
    if (specStr.find_first_of(":@#") == std::string::npos && !isRealInterface(specStr) &&
        CANRegistry::lookup(specStr, entry)) {
        CANSpec spec = parse(entry.spec);
        spec.fdTx = fdTx;
        return spec;
    }

    CANSpec spec;
    spec.fdTx = fdTx;
    std::string rest = specStr;

    size_t at = rest.rfind('@');
    if (at != std::string::npos) {
        spec.rate = CANBitrate::parse(rest.substr(at + 1));
        rest = rest.substr(0, at);
    }

    size_t colon = rest.find(':');
    std::string backend = rest.substr(0, colon);
    std::string target = (colon == std::string::npos ? "" : rest.substr(colon + 1));

    if (backend == "gsusb" || backend.rfind("gsusb#", 0) == 0) {
        // gsusb[:serial][#channel], where the channel can follow either part
        std::string all = (colon == std::string::npos ? backend : target);
        size_t hash = all.find('#');
        if (hash != std::string::npos) {
            spec.channel = std::stoi(all.substr(hash + 1));
            all = all.substr(0, hash);
        }
        spec.backend = "gsusb";
        spec.target = (colon == std::string::npos ? "" : all);
    }
    else if (backend == "slcan") {
        if (target.empty())
            throw std::invalid_argument("slcan needs a serial port: slcan:/dev/cu.usbmodemXXXX[@rate]");
        spec.backend = "slcan";
        spec.target = target;
    }
    else if (backend == "cannelloni") {
        if (target.find(':') == std::string::npos)
            throw std::invalid_argument("cannelloni needs a host and port: cannelloni:127.0.0.1:20000[@rate]");
        spec.backend = "cannelloni";
        spec.target = target;
    }
    else if (backend == "socketcan" || colon == std::string::npos) {
        if (spec.rate.known())
            throw std::invalid_argument("SocketCAN bitrates are set with ip link, not in the spec: " + specStr);
        spec.backend = "socketcan";
        spec.target = (colon == std::string::npos ? backend : target);
    }
    else {
        throw std::invalid_argument("Unknown CAN backend '" + backend + "' in " + specStr);
    }

    return spec;
}

// ========================================
// Subscribers
// ========================================

CANBusSubscriber::CANBusSubscriber(): eventFd(FdCompat::createEvent()) {}

CANBusSubscriber::~CANBusSubscriber() {
    close(eventFd);
}

bool CANBusSubscriber::matches(const CANFrame &frame) {
    if (!filtersSet)
        return true;

    // Same as SocketCAN: error frames only get through an error mask, which canmore never sets
    if (frame.id & CAN_ERR_FLAG)
        return false;

    for (auto &filter : filters) {
        if ((frame.id & filter.can_mask) == (filter.can_id & filter.can_mask))
            return true;
    }
    return false;
}

void CANBusSubscriber::push(const CANFrame &frame) {
    {
        std::unique_lock<std::mutex> guard(lock);
        if (!matches(frame))
            return;

        // Don't grow forever if nobody's reading, like a full socket buffer
        if (queue.size() >= 4096)
            queue.pop_front();
        queue.push_back(frame);
    }
    FdCompat::notifyEvent(eventFd);
}

// ========================================
// Shared buses
// ========================================

std::shared_ptr<CANBus> CANBus::open(const CANSpec &spec) {
    static std::mutex openLock;
    static std::map<std::string, std::weak_ptr<CANBus>> buses;

    std::unique_lock<std::mutex> guard(openLock);

    std::string key = spec.str();
    auto itr = buses.find(key);
    if (itr != buses.end()) {
        if (auto bus = itr->second.lock())
            return bus;
    }

    std::shared_ptr<CANBus> bus;
    if (spec.backend == "cannelloni")
        bus = openCannelloniBus(spec);
    else if (spec.backend == "slcan")
        bus = openSlcanBus(spec);
    else if (spec.backend == "gsusb")
        bus = openGsUsbBus(spec);
    else
        throw std::logic_error("No shared bus for backend " + spec.backend);

    buses[key] = bus;
    return bus;
}

void CANBus::subscribe(const std::shared_ptr<CANBusSubscriber> &sub) {
    std::unique_lock<std::mutex> guard(subLock);
    subscribers.push_back(sub);
}

void CANBus::unsubscribe(const CANBusSubscriber *sub) {
    std::unique_lock<std::mutex> guard(subLock);
    auto itr = subscribers.begin();
    while (itr != subscribers.end()) {
        auto locked = itr->lock();
        if (!locked || locked.get() == sub)
            itr = subscribers.erase(itr);
        else
            itr++;
    }
}

void CANBus::deliver(const CANFrame &frame, const CANBusSubscriber *except) {
    std::vector<std::shared_ptr<CANBusSubscriber>> targets;
    {
        std::unique_lock<std::mutex> guard(subLock);
        for (auto &weak : subscribers) {
            auto sub = weak.lock();
            if (sub && sub.get() != except)
                targets.push_back(sub);
        }
    }

    for (auto &sub : targets) {
        sub->push(frame);
    }
}

void CANBus::receive(const CANFrame &frame) {
    deliver(frame, nullptr);
}

bool CANBus::transmit(const CANFrame &frame, const CANBusSubscriber *from) noexcept {
    if (!send(frame))
        return false;

    try {
        deliver(frame, from);
    } catch (std::exception &) {
        // Loopback is best effort
    }
    return true;
}

// ========================================
// Auto-baud for adapters
// ========================================

// The rates the robots use: internal CAN FD and external classic
static const CANBitrate probeRates[] = { { 1000000, 5000000 }, { 250000, 0 } };

// A bit over two heartbeat intervals
#define PROBE_TIME_MS (2 * CANMORE_HEARTBEAT_INTERVAL_MS + 200)

void CANAdapterBus::receive(const CANFrame &frame) {
    if (probing) {
        // Anything that decodes as a heartbeat means we're at the right rate
        canid_t mask = CAN_EFF_FLAG | CAN_RTR_FLAG | CANMORE_CALC_FILTER_MASK(false, true, true, true);
        canid_t id = CANMORE_CALC_UTIL_ID_C2A(0, CANMORE_CHAN_HEARTBEAT);
        if ((frame.id & mask) == (id & mask) && frame.len == 1 && !frame.fd) {
            std::unique_lock<std::mutex> guard(probeLock);
            heardHeartbeat = true;
            probeNotify.notify_all();
        }
        return;
    }

    CANBus::receive(frame);
}

void CANAdapterBus::startBus(const CANBitrate &requested) {
    if (requested.known()) {
        rate = requested;
        start(rate, false);
        return;
    }

    for (auto &candidate : probeRates) {
        {
            std::unique_lock<std::mutex> guard(probeLock);
            heardHeartbeat = false;
        }
        probing = true;
        start(candidate, true);

        bool found;
        {
            std::unique_lock<std::mutex> guard(probeLock);
            found = probeNotify.wait_for(guard, std::chrono::milliseconds(PROBE_TIME_MS),
                                         [this] { return heardHeartbeat; });
        }
        stop();
        probing = false;

        if (found) {
            rate = candidate;
            start(rate, false);
            return;
        }
    }

    throw std::runtime_error("No CANmore heartbeats heard at 1M/5M or 250k on " + describe() +
                             ". Is it connected to a powered bus? Give the rate (e.g. @1M/5M or @250k) to skip this");
}

// ========================================
// Registry
// ========================================

static std::string registryDir() {
    const char *base = getenv("XDG_RUNTIME_DIR");
    if (!base || !*base)
        base = getenv("TMPDIR");
    if (!base || !*base)
        base = "/tmp";

    std::string dir = std::string(base);
    if (dir.back() != '/')
        dir += '/';
    return dir + "canmore_can-" + std::to_string(getuid());
}

// The registry can be in /tmp, where another user could make our directory first and fill it with their own entries
static bool registryTrusted() {
    struct stat st;
    if (lstat(registryDir().c_str(), &st) < 0)
        return false;
    return S_ISDIR(st.st_mode) && st.st_uid == getuid() && (st.st_mode & (S_IWGRP | S_IWOTH)) == 0;
}

static bool pidAlive(pid_t pid) {
    return pid > 0 && (kill(pid, 0) == 0 || errno == EPERM);
}

static bool readEntry(const std::string &name, CANRegistry::Entry &entry) {
    if (!registryTrusted())
        return false;

    std::ifstream file(registryDir() + "/" + name);
    if (!file)
        return false;

    std::string pidStr;
    entry.name = name;
    if (!std::getline(file, entry.spec) || !std::getline(file, pidStr))
        return false;
    std::getline(file, entry.description);

    try {
        entry.pid = std::stoi(pidStr);
    } catch (std::exception &) {
        return false;
    }

    // Clean up after a daemon that didn't exit cleanly
    if (!pidAlive(entry.pid)) {
        unlink((registryDir() + "/" + name).c_str());
        return false;
    }
    return true;
}

std::vector<CANRegistry::Entry> CANRegistry::list() {
    std::vector<Entry> entries;
    if (!registryTrusted())
        return entries;

    DIR *dir = opendir(registryDir().c_str());
    if (!dir)
        return entries;

    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        if (ent->d_name[0] == '.')
            continue;
        Entry entry;
        if (readEntry(ent->d_name, entry))
            entries.push_back(entry);
    }
    closedir(dir);

    std::sort(entries.begin(), entries.end(), [](const Entry &a, const Entry &b) { return a.name < b.name; });
    return entries;
}

bool CANRegistry::lookup(const std::string &name, Entry &entry) {
    if (name.find('/') != std::string::npos)
        return false;
    return readEntry(name, entry);
}

std::string CANRegistry::freeName(const std::string &prefix) {
    for (int i = 0;; i++) {
        Entry entry;
        std::string name = prefix + std::to_string(i);
        if (!lookup(name, entry))
            return name;
    }
}

void CANRegistry::add(const Entry &entry) {
    if (isRealInterface(entry.name))
        throw std::runtime_error(entry.name + " is already a network interface, pick another name");

    Entry existing;
    if (lookup(entry.name, existing))
        throw std::runtime_error(entry.name + " is already up (pid " + std::to_string(existing.pid) + ")");

    std::string dir = registryDir();
    if (mkdir(dir.c_str(), 0700) < 0 && errno != EEXIST)
        throw std::system_error(errno, std::generic_category(), "mkdir " + dir);
    if (!registryTrusted())
        throw std::runtime_error(dir + " isn't a directory only you can write to, not using it");

    std::string path = dir + "/" + entry.name;
    std::ofstream file(path + ".tmp");
    file << entry.spec << "\n" << entry.pid << "\n" << entry.description << "\n";
    file.close();
    if (!file || rename((path + ".tmp").c_str(), path.c_str()) < 0)
        throw std::runtime_error("Failed to write " + path);
}

void CANRegistry::remove(const std::string &name) {
    Entry entry;
    if (lookup(name, entry) && entry.pid == getpid())
        unlink((registryDir() + "/" + name).c_str());
}

// ========================================
// Enumeration
// ========================================

std::vector<CANDeviceInfo> Canmore::enumerateCANDevices(bool includeVirtual) {
    std::vector<CANDeviceInfo> devices;

#ifdef __linux__
    struct if_nameindex *if_nidxs, *intf;
    if_nidxs = if_nameindex();
    if (if_nidxs != NULL) {
        for (intf = if_nidxs; intf->if_index != 0 || intf->if_name != NULL; intf++) {
            const char *name = intf->if_name;
            bool isVirtual = (name[0] == 'v');
            if (isVirtual && !includeVirtual)
                continue;
            if (isVirtual)
                name++;
            if (name[0] == 'c' && name[1] == 'a' && name[2] == 'n' && (name[3] >= '0' && name[3] <= '9')) {
                devices.push_back({ intf->if_name, intf->if_name, "SocketCAN" });
            }
        }
        if_freenameindex(if_nidxs);
    }
#else
    (void) includeVirtual;
#endif

    for (auto &entry : CANRegistry::list()) {
        devices.push_back({ entry.name, entry.name, entry.description });
    }

    const char *env = getenv("CANMORE_CAN");
    if (env) {
        std::stringstream ss(env);
        std::string spec;
        while (std::getline(ss, spec, ',')) {
            if (!spec.empty())
                devices.push_back({ spec, spec, "from CANMORE_CAN" });
        }
    }

    return devices;
}
