// SocketCAN transport of the control loop (motor_bus.h): an arm on a USB-CAN
// adapter that Linux shows as a CAN interface (gs_usb / candleLight), instead of
// a serial board. The interface is brought up and set to its bit rate outside
// this program. Only standard data frames are exchanged.
#include "motor_bus.h"

#include <stdexcept>

#ifdef __linux__
#include <cerrno>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#endif

namespace trlc {

#ifdef __linux__

namespace {

uint64_t mono_us() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000ULL + static_cast<uint64_t>(ts.tv_nsec) / 1000ULL;
}

class SocketCanBus : public MotorBus {
public:
    ~SocketCanBus() override { close_bounded(0); }

    bool open(const std::string& device) override {
        close_bounded(0);
        if (device.empty() || device.size() >= IFNAMSIZ) {
            error_ = "not a CAN interface name";
            return false;
        }
        const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
        if (fd < 0) return fail("socket");
        struct ifreq ifr = {};
        std::memcpy(ifr.ifr_name, device.c_str(), device.size());
        if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
            fail("no such CAN interface");
            ::close(fd);
            return false;
        }
        struct sockaddr_can addr = {};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
            fail("bind");
            ::close(fd);
            return false;
        }
        fd_ = fd;
        return true;
    }

    // A CAN socket takes a frame at once or refuses it (its send queue is full: the
    // adapter gets no acknowledgement from any motor, or the bus is off). Then wait
    // for room until the deadline, never longer.
    bool write(const uint8_t* frame30, size_t n, int timeout_us) override {
        if (fd_ < 0 || n < 30) return false;
        const CanFrame f = frame_to_can(frame30);
        struct can_frame out = {};
        out.can_id = f.id & CAN_SFF_MASK;
        out.can_dlc = 8;
        std::memcpy(out.data, f.data, 8);
        const uint64_t deadline = mono_us() + static_cast<uint64_t>(timeout_us > 0 ? timeout_us : 0);
        for (;;) {
            const ssize_t w = ::write(fd_, &out, sizeof(out));
            if (w == static_cast<ssize_t>(sizeof(out))) return true;
            if (w < 0 && errno != ENOBUFS && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                return fail("write");
            }
            const uint64_t now = mono_us();
            if (now >= deadline) return false;
            const uint64_t left_us = deadline - now;
            struct pollfd p = {fd_, POLLOUT, 0};
            struct timespec ts = {static_cast<time_t>(left_us / 1000000ULL),
                                  static_cast<long>((left_us % 1000000ULL) * 1000ULL)};
            // ENOBUFS does not always clear POLLOUT, so cap the wait: at most 100 us a try.
            if (ts.tv_sec > 0 || ts.tv_nsec > 100000) ts = {0, 100000};
            ::ppoll(&p, 1, &ts, nullptr);
        }
    }

    size_t read_all(uint8_t* buf, size_t max) override {
        size_t n = 0;
        if (fd_ < 0) return 0;
        while (n + RX_PACKET_LEN <= max) {
            struct can_frame in;
            const ssize_t r = ::read(fd_, &in, sizeof(in));
            if (r != static_cast<ssize_t>(sizeof(in))) break;
            // Only standard data frames are motor replies: no error, remote or extended frames.
            if (in.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG | CAN_EFF_FLAG)) continue;
            CanFrame f;
            f.id = in.can_id & CAN_SFF_MASK;
            const size_t len = in.can_dlc < 8 ? in.can_dlc : 8;
            std::memcpy(f.data, in.data, len);
            can_to_packet(f, buf + n);
            n += RX_PACKET_LEN;
        }
        return n;
    }

    size_t read_with_timeout(uint8_t* buf, size_t max, int timeout_us) override {
        if (fd_ < 0) return 0;
        struct pollfd p = {fd_, POLLIN, 0};
        struct timespec ts = {timeout_us / 1000000, static_cast<long>(timeout_us % 1000000) * 1000L};
        if (::ppoll(&p, 1, &ts, nullptr) <= 0) return 0;
        return read_all(buf, max);
    }

    bool close_bounded(int) override {
        if (fd_ >= 0) ::close(fd_);  // a socket closes at once: nothing is drained
        fd_ = -1;
        return true;
    }

    std::string last_error() const override { return error_; }

private:
    bool fail(const char* what) {
        error_ = std::string(what) + ": " + std::strerror(errno);
        return false;
    }

    int fd_ = -1;
    std::string error_;
};

}  // namespace

#endif  // __linux__

std::unique_ptr<MotorBus> make_motor_bus(const std::string& transport) {
    if (transport.empty() || transport == "serial") return std::make_unique<SerialBus>();
    if (transport == "socketcan") {
#ifdef __linux__
        return std::make_unique<SocketCanBus>();
#else
        throw std::runtime_error("the socketcan transport needs Linux");
#endif
    }
    throw std::invalid_argument("transport must be \"serial\" or \"socketcan\", got: " + transport);
}

} // namespace trlc
