// Seven Damiao motors in memory, as a MotorBus (motor_bus.h): the control loop
// against an arm that is data, with no device, no pty and no thread of its own.
// Every frame the loop writes is answered at once, like a motor does, and kept
// for the test to read. Shared by the tests of what an arm can differ in.
#pragma once

#include <array>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

#include "control_loop.h"
#include "dm_protocol.h"
#include "motor_bus.h"

namespace trlc_test {

using namespace trlc;

struct FakeMotor {
    MotorLimits lim = {12.5f, 30.0f, 10.0f};
    uint8_t code = 0;           // state code: 0 off, 1 on, 8.. a fault
    bool fault_stays = false;   // clear-error does not clear it
    bool silent = false;        // answers nothing
    bool ignores_mode_writes = false;  // keeps its control mode whatever is written
    uint32_t ctrl_mode = 1;     // register 10
    float pos = 0.1f, vel = 0.0f, tau = 0.0f;
    // What it was last told, in the mode it is in.
    bool has_mit = false;
    float mit_kp = 0, mit_kd = 0, mit_q = 0, mit_dq = 0, mit_tau = 0;
    bool has_emit = false;
    float emit_pos = 0;
    uint16_t emit_vel = 0, emit_current = 0;
    // What it was sent in all.
    int enables = 0, disables = 0, clears = 0, set_zeros = 0, mode_writes = 0, saves = 0;
    int mit_frames = 0, emit_frames = 0, frames_in_wrong_mode = 0;
};

struct Shared {
    std::mutex mu;
    std::array<FakeMotor, 8> motor;   // index = slave id 1..7
    std::vector<CanFrame> sent;       // every frame, in order
    bool opened = false, closed = false;
    std::string device;
    // The adapter takes no frame (its queue is full): write() fails and records nothing.
    bool refuse_writes = false;
    int refused = 0;
    // The motors' answers are kept back until this is false again (a receive path that stalls).
    bool hold_replies = false;
    // Another program on the same bus: whenever the loop writes to this motor (0: never),
    // that program's frame is on the bus too and is read like a motor's answer would be.
    uint32_t other_program_after = 0;
    CanFrame other_program_frame;
    // The ids the loop said the motors answer under (MotorBus::expect_replies_from).
    std::vector<uint16_t> reply_ids;
};

class FakeMotorBus : public MotorBus {
public:
    explicit FakeMotorBus(std::shared_ptr<Shared> s) : s_(std::move(s)) {}

    void expect_replies_from(const uint16_t* ids, size_t n) override {
        std::lock_guard<std::mutex> g(s_->mu);
        s_->reply_ids.assign(ids, ids + n);
    }

    bool open(const std::string& device) override {
        std::lock_guard<std::mutex> g(s_->mu);
        s_->opened = true;
        s_->closed = false;
        s_->device = device;
        return true;
    }

    bool write(const uint8_t* frame30, size_t, int) override {
        std::lock_guard<std::mutex> g(s_->mu);
        if (s_->refuse_writes) {
            ++s_->refused;
            return false;
        }
        const CanFrame f = frame_to_can(frame30);
        s_->sent.push_back(f);
        handle(f);
        const uint32_t to = f.id == 0x7FF ? f.data[0] : f.id;   // 0x7FF: a register or refresh frame
        if (s_->other_program_after != 0 && to == s_->other_program_after) push(s_->other_program_frame);
        return true;
    }

    size_t read_all(uint8_t* buf, size_t max) override {
        std::lock_guard<std::mutex> g(s_->mu);
        size_t n = 0;
        if (s_->hold_replies) return 0;
        while (!rx_.empty() && n + RX_PACKET_LEN <= max) {
            std::memcpy(buf + n, rx_.front().data(), RX_PACKET_LEN);
            rx_.pop_front();
            n += RX_PACKET_LEN;
        }
        return n;
    }

    size_t read_with_timeout(uint8_t* buf, size_t max, int) override { return read_all(buf, max); }

    bool close_bounded(int) override {
        std::lock_guard<std::mutex> g(s_->mu);
        s_->closed = true;
        rx_.clear();
        return true;
    }

private:
    static float u2f(uint16_t x, float lo, float hi, int bits) { return uint_to_float(x, lo, hi, bits); }

    void reply_state(uint8_t id) {
        const FakeMotor& m = s_->motor[id];
        if (m.silent) return;
        CanFrame r;
        r.id = 0x10u + id;
        const uint16_t q = float_to_uint(m.pos, -m.lim.q_max, m.lim.q_max, 16);
        const uint16_t dq = float_to_uint(m.vel, -m.lim.dq_max, m.lim.dq_max, 12);
        const uint16_t t = float_to_uint(m.tau, -m.lim.tau_max, m.lim.tau_max, 12);
        r.data[0] = static_cast<uint8_t>(id | (m.code << 4));
        r.data[1] = q >> 8;
        r.data[2] = q & 0xFF;
        r.data[3] = dq >> 4;
        r.data[4] = static_cast<uint8_t>(((dq & 0xF) << 4) | ((t >> 8) & 0xF));
        r.data[5] = t & 0xFF;
        r.data[6] = 30;
        r.data[7] = 31;
        push(r);
    }

    void push(const CanFrame& r) {
        std::array<uint8_t, RX_PACKET_LEN> p;
        can_to_packet(r, p.data());
        rx_.push_back(p);
    }

    void handle(const CanFrame& f) {
        if (f.id == 0x7FF) {
            const uint8_t id = f.data[0];
            if (id < 1 || id > 7) return;
            FakeMotor& m = s_->motor[id];
            if (f.data[2] == 0xCC) {
                reply_state(id);
            } else if (f.data[2] == 0x55 || f.data[2] == 0x33 || f.data[2] == 0xAA) {
                if (f.data[2] == 0xAA) ++m.saves;
                if (f.data[2] == 0x55) {
                    ++m.mode_writes;
                    if (f.data[3] == 10 && !m.ignores_mode_writes) {
                        m.ctrl_mode = f.data[4];
                        m.has_mit = m.has_emit = false;  // a new mode starts without a command
                    }
                }
                if (m.silent) return;
                CanFrame ack;
                ack.id = 0x10u + id;
                std::memcpy(ack.data, f.data, 8);
                if (f.data[3] == 10) {
                    ack.data[4] = static_cast<uint8_t>(m.ctrl_mode);
                    ack.data[5] = ack.data[6] = ack.data[7] = 0;
                }
                push(ack);
            }
            return;
        }
        const uint8_t id = static_cast<uint8_t>(f.id & 0xFF);
        if (id < 1 || id > 7) return;
        FakeMotor& m = s_->motor[id];
        static const uint8_t ff7[7] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        if (f.id < 0x100 && std::memcmp(f.data, ff7, 7) == 0 && f.data[7] >= 0xFB) {
            switch (f.data[7]) {
                case 0xFC: ++m.enables; if (m.code < 8) m.code = 1; break;
                case 0xFD: ++m.disables; if (m.code < 8) m.code = 0; m.has_mit = m.has_emit = false; break;
                case 0xFE: ++m.set_zeros; m.pos = 0.0f; break;
                case 0xFB: ++m.clears; if (m.code >= 8 && !m.fault_stays) m.code = 0; break;
                default: break;
            }
            reply_state(id);
            return;
        }
        if (f.id >= 0x300) {            // position with force limit (mode 4)
            ++m.emit_frames;
            if (m.ctrl_mode == 4 && m.code == 1) {
                m.has_emit = true;
                std::memcpy(&m.emit_pos, f.data, 4);
                m.emit_vel = static_cast<uint16_t>(f.data[4] | (f.data[5] << 8));
                m.emit_current = static_cast<uint16_t>(f.data[6] | (f.data[7] << 8));
            } else {
                ++m.frames_in_wrong_mode;
            }
        } else if (f.id >= 0x200) {     // speed (mode 3): the gripper homing of a DK1
            if (m.ctrl_mode == 3 && m.code == 1) m.tau = 2.0f;  // at its stop at once
        } else {                        // MIT (mode 1)
            ++m.mit_frames;
            if (m.ctrl_mode == 1 && m.code == 1) {
                m.has_mit = true;
                const uint16_t q = static_cast<uint16_t>((f.data[0] << 8) | f.data[1]);
                const uint16_t dq = static_cast<uint16_t>((f.data[2] << 4) | (f.data[3] >> 4));
                const uint16_t kp = static_cast<uint16_t>(((f.data[3] & 0xF) << 8) | f.data[4]);
                const uint16_t kd = static_cast<uint16_t>((f.data[5] << 4) | (f.data[6] >> 4));
                const uint16_t t = static_cast<uint16_t>(((f.data[6] & 0xF) << 8) | f.data[7]);
                m.mit_q = u2f(q, -m.lim.q_max, m.lim.q_max, 16);
                m.mit_dq = u2f(dq, -m.lim.dq_max, m.lim.dq_max, 12);
                m.mit_kp = u2f(kp, 0.0f, 500.0f, 12);
                m.mit_kd = u2f(kd, 0.0f, 5.0f, 12);
                m.mit_tau = u2f(t, -m.lim.tau_max, m.lim.tau_max, 12);
            } else {
                ++m.frames_in_wrong_mode;
            }
        }
        reply_state(id);
    }

    std::shared_ptr<Shared> s_;
    std::deque<std::array<uint8_t, RX_PACKET_LEN>> rx_;
};

// A DK1's seven motors, on the fake bus: every field at its default.
inline RtLoopConfig dk1_config() {
    RtLoopConfig cfg;
    cfg.serial_port = "fake";
    cfg.label = "left";
    cfg.rt_use_mlockall = false;
    cfg.rt_priority = 0;
    cfg.open_settle_ms = 0;
    cfg.gripper_cal_timeout_s = 2.0;
    const MotorType types[7] = {MotorType::DM4340, MotorType::DM4340, MotorType::DM4340,
                                MotorType::DM4310, MotorType::DM4310, MotorType::DM4310,
                                MotorType::DM4310};
    for (int i = 0; i < 7; ++i) {
        MotorDescriptor m;
        m.name = i < 6 ? "joint_" + std::to_string(i + 1) : "gripper";
        m.type = types[i];
        m.slave_id = static_cast<uint16_t>(i + 1);
        m.master_id = static_cast<uint16_t>(0x11 + i);
        cfg.motors.push_back(m);
    }
    return cfg;
}

inline std::shared_ptr<Shared> dk1_motors() {
    auto s = std::make_shared<Shared>();
    for (int id = 1; id <= 3; ++id) s->motor[static_cast<size_t>(id)].lim = {12.5f, 8.0f, 28.0f};
    return s;
}

} // namespace trlc_test
