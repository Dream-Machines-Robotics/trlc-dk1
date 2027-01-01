// How long a motor waits for its first command at a start, and what the loop does when
// that is too long.
//
// Some motors switch themselves off when no command comes for a set time (their CAN
// timeout). From the moment the start switches the first motor on until the loop's first
// cycle, no command is sent. The start is built so this gap holds only steps with a bound
// (the model is loaded and the memory locked before), and an arm that names its limit
// (max_start_gap_ms) is not driven when the gap was longer.
//
// The loop runs on a virtual clock against scripted motors (virtual_rig.h), so the numbers
// are the waits the code itself makes: sleeps and the time it waits for answers. The time
// the processor and a real bus take is not in them.
#if !defined(__linux__)
#include <cstdio>
int main() {
    std::printf("test_start_timing: skipped, Linux only\n");
    return 0;
}
#else

#include <atomic>
#include <stdexcept>

#include "virtual_rig.h"

namespace {

constexpr int kLimitMs = 300;

// An arm whose motors have a CAN timeout and were set up by their maker: no mode write,
// no homing at start, faults cleared, a failed start leaves no motor switched off.
RtLoopConfig arm_with_timeout() {
    RtLoopConfig cfg;
    cfg.serial_port = "scripted";
    cfg.label = "left";
    cfg.rt_use_mlockall = false;
    cfg.rt_priority = 0;
    cfg.open_settle_ms = 0;
    cfg.write_joint_mode_on_start = false;
    cfg.clear_errors_on_start = true;
    cfg.wrap_start_position = true;
    cfg.gripper_home_at_start = false;
    cfg.gripper_mode_on_stop = 1;
    cfg.disable_torque_on_disconnect = false;
    cfg.max_start_gap_ms = kLimitMs;
    const MotorType types[7] = {MotorType::DM4340, MotorType::DM4340, MotorType::DM4340, MotorType::DM4310,
                                MotorType::DM4310, MotorType::DM4310, MotorType::DM4310};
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

void fresh_motors() {
    board::reset();
    for (int id = 1; id <= 3; ++id) {
        board::motor[id].dq_max = 8.0f;
        board::motor[id].tau_max = 28.0f;
    }
}

const uint8_t kFf7[7] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Switch on (0xFC), switch off (0xFD), set zero (0xFE), clear a fault (0xFB).
bool is_special(const board::Sent& s, uint8_t last) {
    return s.can_id < 0x100 && std::memcmp(s.data, kFf7, 7) == 0 && s.data[7] == last;
}

// A frame that tells a motor what to do: not a register frame and not one of the above.
bool is_command(const board::Sent& s) {
    const bool special = s.can_id < 0x100 && std::memcmp(s.data, kFf7, 7) == 0 && s.data[7] >= 0xFB;
    return s.can_id != 0x7FF && !special;
}

int count_special(uint8_t last) {
    int n = 0;
    for (const auto& s : board::sent) n += is_special(s, last) ? 1 : 0;
    return n;
}

// ms from the first switch-on frame to the first command of the loop's thread, per the
// frames on the bus. -1: no command was sent.
double gap_on_the_bus() {
    uint64_t on = 0, first = 0;
    for (const auto& s : board::sent) {
        if (on == 0 && is_special(s, 0xFC)) on = s.t_ns;
        if (first == 0 && s.from_loop_thread && is_command(s)) first = s.t_ns;
    }
    return (on == 0 || first == 0) ? -1.0 : static_cast<double>(first - on) / 1e6;
}

struct Outcome {
    bool started = false;
    std::string refused;
    double gap_ms = -1.0;       // what the loop says
    double bus_gap_ms = -1.0;   // what the frames say
};

Outcome start_once(const RtLoopConfig& cfg) {
    Outcome o;
    RtControlLoop loop(cfg);
    // The loop's thread is held at the end of cycle 12, after its ten warm-up cycles and its
    // first commands, until stop() asks it to end. So the first commands are on the bus on
    // every run, also of an arm whose start does not wait for them.
    std::atomic<bool> reached{false};
    vclock::at_cycle_end = [&](int c) {
        if (c == 12) {
            reached.store(true);
            while (loop.is_running()) vclock::real_pause();
        }
    };
    try {
        loop.start();
        o.started = true;
        o.gap_ms = loop.start_gap_ms();
        while (!reached.load()) vclock::real_pause();
        loop.stop(2000);
    } catch (const std::runtime_error& e) {
        o.refused = e.what();
    }
    vclock::at_cycle_end = nullptr;
    o.bus_gap_ms = gap_on_the_bus();
    return o;
}

void test_motors_that_answer_at_once() {
    fresh_motors();
    const Outcome o = start_once(arm_with_timeout());
    assert(o.started);
    assert(o.bus_gap_ms > 0.0 && o.bus_gap_ms < kLimitMs);
    // What the loop says is what the frames on the bus say.
    assert(o.gap_ms > o.bus_gap_ms - 0.5 && o.gap_ms < o.bus_gap_ms + 0.5);
    std::printf("  answers at once: first command %.1f ms after switch-on (limit %d ms): PASS\n", o.bus_gap_ms,
                kLimitMs);
}

void test_motors_that_answer_late() {
    // 2 ms: far slower than a motor on a 1 Mbit bus. 9 ms: the slowest answer the start
    // still takes in time (it waits 10 ms for a state).
    for (const uint64_t late_ms : {2ULL, 9ULL}) {
        fresh_motors();
        board::reply_delay_ns = late_ms * 1000000ULL;
        const Outcome o = start_once(arm_with_timeout());
        assert(o.started);
        assert(o.bus_gap_ms > 0.0 && o.bus_gap_ms < kLimitMs);
        std::printf("  every answer %llu ms late: first command %.1f ms after switch-on: PASS\n",
                    static_cast<unsigned long long>(late_ms), o.bus_gap_ms);
    }
}

void test_a_start_that_takes_too_long_drives_nothing() {
    for (const bool keep_on : {false, true}) {
        fresh_motors();
        board::slow_switch_on_ns = 70ULL * 1000000ULL;   // seven of them: 490 ms
        RtLoopConfig cfg = arm_with_timeout();
        cfg.keep_on_after_failed_start = keep_on;
        const Outcome o = start_once(cfg);
        assert(!o.started);
        assert(o.refused.find("longer than the 300 ms") != std::string::npos);
        assert(o.refused.find("Nothing was driven") != std::string::npos);
        assert(o.bus_gap_ms < 0.0);   // not one command
        // Left as after any failed start: all switched off, or untouched where they carry the arm.
        assert(count_special(0xFD) == (keep_on ? 0 : 7));
    }
    std::printf("  a start of more than 490 ms is refused, no command sent: PASS\n");
}

void test_too_long_only_with_the_warm_up_drives_nothing_either() {
    // 35 ms a switch-on, seven of them, and 50 ms of settling: 295 ms when the loop's thread
    // starts, 335 ms after its ten warm-up cycles.
    fresh_motors();
    board::slow_switch_on_ns = 35ULL * 1000000ULL;
    const Outcome o = start_once(arm_with_timeout());
    assert(!o.started);
    assert(o.refused.find("took 335 ms") != std::string::npos);
    assert(o.bus_gap_ms < 0.0);
    assert(count_special(0xFD) == 7);
    // 30 ms a switch-on is just in time.
    fresh_motors();
    board::slow_switch_on_ns = 30ULL * 1000000ULL;
    const Outcome in_time = start_once(arm_with_timeout());
    assert(in_time.started && in_time.bus_gap_ms <= kLimitMs);
    std::printf("  335 ms with the warm-up is refused, %.0f ms runs: PASS\n", in_time.bus_gap_ms);
}

void test_motors_without_a_timeout_are_not_timed() {
    fresh_motors();
    board::slow_switch_on_ns = 70ULL * 1000000ULL;
    RtLoopConfig cfg = arm_with_timeout();
    cfg.max_start_gap_ms = 0;   // as a DK1
    const Outcome o = start_once(cfg);
    assert(o.started);
    assert(o.bus_gap_ms > kLimitMs);
    std::printf("  no limit named (a DK1): the same slow start runs, %.0f ms: PASS\n", o.bus_gap_ms);
}

void test_a_silent_motor_is_refused_not_driven() {
    fresh_motors();
    board::motor[3].silent = true;
    const Outcome o = start_once(arm_with_timeout());
    assert(!o.started);
    assert(o.refused.find("Motor initialization failed") != std::string::npos);
    assert(o.bus_gap_ms < 0.0);
    std::printf("  one joint silent: refused, no command sent: PASS\n");
}

}  // namespace

int main() {
    vclock::main_thread = pthread_self();
    std::printf("test_start_timing\n");
    test_motors_that_answer_at_once();
    test_motors_that_answer_late();
    test_a_start_that_takes_too_long_drives_nothing();
    test_too_long_only_with_the_warm_up_drives_nothing_either();
    test_motors_without_a_timeout_are_not_timed();
    test_a_silent_motor_is_refused_not_driven();
    std::printf("test_start_timing: all PASS\n");
    return 0;
}

#endif  // __linux__
