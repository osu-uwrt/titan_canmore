#pragma once

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <sys/socket.h>
#include <system_error>
#include <unistd.h>

#ifdef __linux__
#include <sys/eventfd.h>
#include <sys/timerfd.h>
#else
#include <sys/event.h>
#endif

namespace Canmore {

/**
 * @brief Portable stand-ins for the Linux-only fd calls (eventfd, timerfd, accept4, SOCK_NONBLOCK/SOCK_CLOEXEC).
 *
 * On Linux these are the real eventfd/timerfd. Elsewhere they're a kqueue fd, which poll() reports readable once the
 * user event or timer fires, so callers can keep polling a single fd either way.
 */
namespace FdCompat {

/**
 * @brief Sets FD_CLOEXEC (and optionally O_NONBLOCK) on a fd, closing it on failure
 */
inline int setFlags(int fd, bool nonblock) {
    if (fd < 0)
        return fd;

    if (fcntl(fd, F_SETFD, FD_CLOEXEC) < 0 ||
        (nonblock && fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK) < 0)) {
        int err = errno;
        close(fd);
        errno = err;
        return -1;
    }
    return fd;
}

/**
 * @brief socket() with close-on-exec set, and optionally non-blocking
 */
inline int openSocket(int domain, int type, int protocol, bool nonblock) {
    return setFlags(socket(domain, type, protocol), nonblock);
}

/**
 * @brief accept() with close-on-exec set, and optionally non-blocking
 */
inline int acceptSocket(int fd, struct sockaddr *addr, socklen_t *addrlen, bool nonblock) {
    return setFlags(accept(fd, addr, addrlen), nonblock);
}

/**
 * @brief Creates a non-blocking event fd which becomes readable after notifyEvent
 */
inline int createEvent() {
#ifdef __linux__
    int fd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
#else
    int fd = setFlags(kqueue(), false);
    if (fd >= 0) {
        struct kevent ev;
        EV_SET(&ev, 1, EVFILT_USER, EV_ADD | EV_CLEAR, 0, 0, NULL);
        if (kevent(fd, &ev, 1, NULL, 0, NULL) < 0) {
            int err = errno;
            close(fd);
            errno = err;
            return -1;
        }
    }
#endif
    if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), "createEvent");
    }
    return fd;
}

/**
 * @brief Wakes up anything polling the event fd. Safe to call from a signal handler
 *
 * @return true on success, false on failure (errno set)
 */
inline bool notifyEvent(int fd) noexcept {
#ifdef __linux__
    uint64_t data = 1;
    return write(fd, &data, sizeof(data)) == sizeof(data);
#else
    struct kevent ev;
    EV_SET(&ev, 1, EVFILT_USER, 0, NOTE_TRIGGER, 0, NULL);
    return kevent(fd, &ev, 1, NULL, 0, NULL) == 0;
#endif
}

/**
 * @brief Clears a pending event or timer expiry, so the fd stops reporting readable
 *
 * @return true if something was pending, false otherwise
 */
inline bool clearEvent(int fd) {
#ifdef __linux__
    uint64_t data;
    if (read(fd, &data, sizeof(data)) != sizeof(data)) {
        if (errno == EAGAIN)
            return false;
        throw std::system_error(errno, std::generic_category(), "clearEvent read");
    }
    return true;
#else
    struct kevent ev;
    struct timespec zero = { 0, 0 };
    int rc = kevent(fd, NULL, 0, &ev, 1, &zero);
    if (rc < 0) {
        throw std::system_error(errno, std::generic_category(), "clearEvent kevent");
    }
    return rc > 0;
#endif
}

/**
 * @brief Creates a non-blocking one-shot timer fd, armed with setTimer and cleared with clearEvent
 */
inline int createTimer() {
#ifdef __linux__
    int fd = timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC);
#else
    int fd = setFlags(kqueue(), false);
#endif
    if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), "createTimer");
    }
    return fd;
}

/**
 * @brief Arms the timer to fire once after timeoutMs. A timeout of 0 disarms it (like timerfd_settime)
 */
inline void setTimer(int fd, long timeoutMs) {
#ifdef __linux__
    itimerspec nextFire = { .it_interval = { .tv_sec = 0, .tv_nsec = 0 },
                            .it_value = { .tv_sec = timeoutMs / 1000, .tv_nsec = (timeoutMs % 1000) * 1000000 } };
    if (timerfd_settime(fd, 0, &nextFire, NULL) < 0) {
        throw std::system_error(errno, std::generic_category(), "timerfd_settime");
    }
#else
    // Drop any old timer and pending expiry first, then arm the new one
    struct kevent ev;
    EV_SET(&ev, 1, EVFILT_TIMER, EV_DELETE, 0, 0, NULL);
    if (kevent(fd, &ev, 1, NULL, 0, NULL) < 0 && errno != ENOENT) {
        throw std::system_error(errno, std::generic_category(), "setTimer kevent delete");
    }
    if (timeoutMs > 0) {
        EV_SET(&ev, 1, EVFILT_TIMER, EV_ADD | EV_ONESHOT, 0, timeoutMs, NULL);
        if (kevent(fd, &ev, 1, NULL, 0, NULL) < 0) {
            throw std::system_error(errno, std::generic_category(), "setTimer kevent add");
        }
    }
#endif
}

};  // namespace FdCompat

};  // namespace Canmore
