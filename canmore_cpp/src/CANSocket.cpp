#include "canmore_cpp/CANSocket.hpp"

#include <net/if.h>
#include <stdexcept>
#include <system_error>

using namespace Canmore;

static std::string ifIndexToSpec(int ifIndex) {
    char nameBuf[IF_NAMESIZE];
    if (if_indextoname(ifIndex, nameBuf) != nameBuf) {
        throw std::system_error(errno, std::generic_category(), "CAN if_indextoname");
    }
    return std::string("socketcan:") + nameBuf;
}

CANSocket::CANSocket(int ifIndex, bool forceNoCanFd):
    CANTransport(ifIndexToSpec(ifIndex), forceNoCanFd), ifIndex(ifIndex) {}
