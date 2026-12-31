#pragma once

#include <string>
#include <sys/types.h>
#include <vector>

namespace Canmore {

/**
 * @brief The buses brought up with `canmore_can up`, so other processes can find them by name.
 *
 * Each one is a file in a per-user directory ($XDG_RUNTIME_DIR, $TMPDIR or /tmp, then canmore_can-<uid>) holding the
 * cannelloni spec of the hub serving it, the pid serving it and a description. Entries whose pid has exited are
 * ignored and cleaned up. The directory is ignored unless this user owns it and nobody else can write to it.
 *
 * Real network interfaces come first: an entry named like one is never used to open a bus, and can't be added.
 */
namespace CANRegistry {

    struct Entry {
        std::string name;         // e.g. gsusb0
        std::string spec;         // e.g. cannelloni:127.0.0.1:20000@1M/5M
        std::string description;  // e.g. "gs_usb 004A00213130500920353836 (1M/5M)"
        pid_t pid;
    };

    /**
     * @brief Lists the live entries
     */
    std::vector<Entry> list();

    /**
     * @brief Looks up a name. Returns false if there's no live entry with it
     */
    bool lookup(const std::string &name, Entry &entry);

    /**
     * @brief Picks the first free name with the prefix (prefix0, prefix1, ...)
     */
    std::string freeName(const std::string &prefix);

    /**
     * @brief Registers this process as serving the entry. Throws if the name is taken by a live process
     */
    void add(const Entry &entry);

    /**
     * @brief Removes the entry, if this process registered it
     */
    void remove(const std::string &name);

}  // namespace CANRegistry

};  // namespace Canmore
