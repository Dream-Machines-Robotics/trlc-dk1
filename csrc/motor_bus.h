// What the control loop needs from the wire to its motors, so that the same loop
// drives an arm on a serial USB-CAN board and an arm on a SocketCAN adapter.
//
// The loop speaks one format on both: it writes the 30-byte frames of
// dm_protocol.h (build_send_frame) and reads a stream of 16-byte reply packets
// (PacketParser). A serial board takes and gives exactly those bytes. A SocketCAN
// bus carries plain CAN frames, so its transport translates each way
// (frame_to_can / can_to_packet below) and the loop never knows the difference.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#include "dm_protocol.h"
#include "serial_port.h"

namespace trlc {

class MotorBus {
public:
    virtual ~MotorBus() = default;

    // The ids the motors answer under, told before open(). A bus that carries other
    // traffic too (a CAN interface) then hands on only frames with these ids.
    virtual void expect_replies_from(const uint16_t* /*ids*/, size_t /*n*/) {}
    // Opens the device (a tty path or a CAN interface name). False = could not.
    virtual bool open(const std::string& device) = 0;
    // One 30-byte frame out within timeout_us, never blocking longer. False =
    // the bus did not take it in time.
    virtual bool write(const uint8_t* frame30, size_t n, int timeout_us) = 0;
    // Whatever replies have arrived, as 16-byte packets, without blocking.
    virtual size_t read_all(uint8_t* buf, size_t max) = 0;
    // Waits up to timeout_us for replies, then reads what is there.
    virtual size_t read_with_timeout(uint8_t* buf, size_t max, int timeout_us) = 0;
    // Closes within about timeout_ms. False = the close is still pending.
    virtual bool close_bounded(int timeout_ms) = 0;
    // What failed last, for the error a person reads ("No such device").
    virtual std::string last_error() const { return {}; }
};

// The serial USB-CAN board of a DK1: the bytes go out and come in as they are.
class SerialBus : public MotorBus {
public:
    bool open(const std::string& device) override { return port_.open(device, 921600); }
    bool write(const uint8_t* frame30, size_t n, int timeout_us) override {
        return port_.write(frame30, n, timeout_us);
    }
    size_t read_all(uint8_t* buf, size_t max) override { return port_.read_all(buf, max); }
    size_t read_with_timeout(uint8_t* buf, size_t max, int timeout_us) override {
        return port_.read_with_timeout(buf, max, timeout_us);
    }
    bool close_bounded(int timeout_ms) override { return port_.close_bounded(timeout_ms); }

private:
    SerialPort port_;
};

// --- 30-byte frame <-> CAN frame ---------------------------------------------

struct CanFrame {
    uint32_t id = 0;
    uint8_t data[8] = {};
};

// The CAN frame inside a 30-byte send frame (build_send_frame).
inline CanFrame frame_to_can(const uint8_t* frame30) {
    CanFrame f;
    f.id = static_cast<uint32_t>(frame30[13]) | (static_cast<uint32_t>(frame30[14]) << 8);
    std::memcpy(f.data, frame30 + 21, 8);
    return f;
}

// A received CAN frame as the 16-byte packet a serial board would have sent for it.
inline void can_to_packet(const CanFrame& f, uint8_t* packet16) {
    std::memset(packet16, 0, RX_PACKET_LEN);
    packet16[0] = RX_HEADER;
    packet16[1] = 0x11;  // a received data frame (decode_cmd)
    packet16[3] = f.id & 0xFF;
    packet16[4] = (f.id >> 8) & 0xFF;
    packet16[5] = (f.id >> 16) & 0xFF;
    packet16[6] = (f.id >> 24) & 0xFF;
    std::memcpy(packet16 + 7, f.data, 8);
    packet16[RX_PACKET_LEN - 1] = RX_TAIL;
}

// "serial" (default) or "socketcan". Throws std::invalid_argument on another name and
// std::runtime_error for "socketcan" where the system has none.
std::unique_ptr<MotorBus> make_motor_bus(const std::string& transport);

} // namespace trlc
