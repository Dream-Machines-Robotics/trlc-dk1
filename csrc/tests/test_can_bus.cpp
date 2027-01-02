// The CAN bus of can_bus.cpp and the loop on it, with real CAN sockets: seven fake motors
// answer on a virtual CAN interface (vcan), the loop talks to them through the kernel as
// it does to an arm.
//
// It needs two virtual CAN interfaces and runs only where they exist: one that is up
// (TRLC_TEST_VCAN names it, default vcan0) and one that is down (TRLC_TEST_VCAN_DOWN,
// default vcan_down). To make them, as root:
//   ip link add dev vcan0 type vcan && ip link set up vcan0
//   ip link add dev vcan_down type vcan
// Without the first the test is skipped: it says so and ends with code 77, which ctest
// shows as skipped, not as passed. With TRLC_TEST_VCAN_REQUIRED=1 a missing interface is a
// failure: for a machine that is meant to run it.
// A virtual interface reaches no hardware. Never name a real one (can0, can_follower_l): the
// test switches its "motors" on and sends them commands.
// It runs on the real clock (the start's gap of at most 300 ms, comm loss after 50 cycles),
// unlike the tests on virtual_rig.h. On a machine under load it can fail without a fault in
// the code, so it is not for a required check as it is (ctest label real_clock).
#if !defined(__linux__)
#include <cstdio>
int main() {
    std::printf("test_can_bus: skipped, Linux only\n");
    return 0;
}
#else

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "control_loop.h"
#include "fake_motors.h"

using namespace trlc;
using namespace trlc_test;

namespace {

bool wait_for(const std::function<bool()>& cond, int timeout_ms = 20000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (cond()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));  // sleep-ok: poll
    }
    return cond();
}

template <typename F>
auto locked(const std::shared_ptr<Shared>& s, F f) {
    std::lock_guard<std::mutex> g(s->mu);
    return f();
}

int open_can(const std::string& ifname) {
    const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
    if (fd < 0) return -1;
    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(::if_nametoindex(ifname.c_str()));
    if (addr.can_ifindex == 0 || ::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

// The seven fake motors of fake_motors.h, put on the interface: every frame that comes in
// goes to them, every answer of theirs goes out.
class MotorsOnCan {
  public:
    MotorsOnCan(const std::string& ifname, std::shared_ptr<Shared> s) : motors_(std::move(s)), fd_(open_can(ifname)) {
        assert(fd_ >= 0);
        motors_.open(ifname);
        thread_ = std::thread([this] { run(); });
    }
    ~MotorsOnCan() {
        running_.store(false);
        thread_.join();
        ::close(fd_);
    }

  private:
    void run() {
        while (running_.load()) {
            struct pollfd p {fd_, POLLIN, 0};
            if (::poll(&p, 1, 20) <= 0) continue;
            struct can_frame in {};
            if (::read(fd_, &in, sizeof(in)) != static_cast<ssize_t>(sizeof(in))) continue;
            uint8_t frame30[30];
            build_send_frame(frame30, static_cast<uint16_t>(in.can_id & CAN_SFF_MASK), in.data);
            motors_.write(frame30, sizeof(frame30), 0);
            uint8_t packets[16 * RX_PACKET_LEN];
            const size_t n = motors_.read_all(packets, sizeof(packets));
            for (size_t at = 0; at + RX_PACKET_LEN <= n; at += RX_PACKET_LEN) {
                struct can_frame out {};
                out.can_id = decode_can_id(packets + at);
                out.can_dlc = 8;
                std::memcpy(out.data, packets + at + 7, 8);
                const ssize_t w = ::write(fd_, &out, sizeof(out));
                (void)w;
            }
        }
    }

    FakeMotorBus motors_;
    int fd_;
    std::atomic<bool> running_{true};
    std::thread thread_;
};

std::shared_ptr<Shared> arm_motors() {
    auto s = std::make_shared<Shared>();
    for (int id = 1; id <= 3; ++id) s->motor[static_cast<size_t>(id)].lim = {12.5f, 10.0f, 28.0f};
    return s;
}

// An arm on a CAN adapter whose motors were set up by their maker (as in
// test_arm_capabilities.cpp), on the real bus of can_bus.cpp.
RtLoopConfig arm_on(const std::string& ifname) {
    RtLoopConfig cfg = dk1_config();
    cfg.transport = "socketcan";
    cfg.serial_port = ifname;
    cfg.open_settle_ms = 0;
    cfg.write_joint_mode_on_start = false;
    cfg.clear_errors_on_start = true;
    cfg.wrap_start_position = true;
    cfg.gripper_home_at_start = false;
    cfg.gripper_mode_on_stop = 1;
    cfg.disable_torque_on_disconnect = false;
    cfg.max_start_gap_ms = 300;
    cfg.start_limit_slack = 0.1;
    cfg.unanswered_frame_limit = 9;
    cfg.comm_loss_disable_retries = 25;
    for (auto& m : cfg.motors) {
        if (m.type == MotorType::DM4340) m.dq_max = 10.0f;
    }
    return cfg;
}

void send_raw(int fd, uint32_t id, const uint8_t* data8) {
    struct can_frame out {};
    out.can_id = id;
    out.can_dlc = 8;
    std::memcpy(out.data, data8, 8);
    assert(::write(fd, &out, sizeof(out)) == static_cast<ssize_t>(sizeof(out)));
}

// The frames waiting on a socket, until none comes for 100 ms.
std::vector<struct can_frame> read_frames(int fd) {
    std::vector<struct can_frame> out;
    for (;;) {
        struct pollfd p {fd, POLLIN, 0};
        if (::poll(&p, 1, 100) <= 0) return out;
        struct can_frame in {};
        if (::read(fd, &in, sizeof(in)) == static_cast<ssize_t>(sizeof(in))) out.push_back(in);
    }
}

// Until the loop has run n more cycles.
void run_cycles(RtControlLoop& loop, uint64_t n) {
    const uint64_t until = loop.get_health().loop_count + n;
    assert(wait_for([&] { return loop.get_health().loop_count >= until; }));
}

void test_a_frame_goes_out_and_the_answer_comes_in(const std::string& ifname) {
    auto s = arm_motors();
    MotorsOnCan motors(ifname, s);
    std::unique_ptr<MotorBus> bus = make_motor_bus("socketcan");
    assert(bus->open(ifname));

    uint8_t frame[30];
    uint8_t rx[64];
    build_refresh_frame(frame, 2);
    assert(bus->write(frame, sizeof(frame), 500));
    const size_t n = bus->read_with_timeout(rx, sizeof(rx), 200000);
    assert(n == RX_PACKET_LEN);
    assert(decode_cmd(rx) == 0x11 && decode_can_id(rx) == 0x12);
    locked(s, [&] { assert(s->sent.size() == 1 && s->sent[0].id == 0x7FF && s->sent[0].data[0] == 2); return 0; });

    // A motor that does not answer: the read comes back empty after its time.
    locked(s, [&] { s->motor[3].silent = true; return 0; });
    build_refresh_frame(frame, 3);
    assert(bus->write(frame, sizeof(frame), 500));
    assert(bus->read_with_timeout(rx, sizeof(rx), 20000) == 0);
    assert(bus->close_bounded(500));

    // An interface that does not exist is named in the error.
    std::unique_ptr<MotorBus> none = make_motor_bus("socketcan");
    assert(!none->open("no_such_can"));
    assert(none->last_error().rfind("no such CAN interface", 0) == 0);
    std::printf("  a frame goes out and the answer comes in: PASS\n");
}

void test_an_interface_that_is_down_is_refused_at_the_start(const std::string& down) {
    std::unique_ptr<MotorBus> bus = make_motor_bus("socketcan");
    assert(!bus->open(down));
    assert(bus->last_error() == "the CAN interface is down");
    RtControlLoop loop(arm_on(down));
    std::string said;
    try {
        loop.start();
    } catch (const std::runtime_error& e) {
        said = e.what();
    }
    assert(said == "Failed to open CAN interface " + down + " (the CAN interface is down)");
    std::printf("  an interface that is down: refused when it is opened: PASS\n");
}

void test_only_the_motors_answers_come_in(const std::string& ifname) {
    // The bus was told which ids the motors answer under. What another program sends on
    // the interface (its commands to a motor, its register reads) never reaches the loop.
    std::unique_ptr<MotorBus> bus = make_motor_bus("socketcan");
    const uint16_t ids[7] = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};
    bus->expect_replies_from(ids, 7);
    assert(bus->open(ifname));
    const int other = open_can(ifname);
    assert(other >= 0);
    const uint8_t data[8] = {0x12, 0x80, 0x00, 0x7F, 0xF7, 0xFF, 30, 31};
    send_raw(other, 0x002, data);                 // to motor 2, as a command
    send_raw(other, 0x7FF, data);                 // a register frame
    send_raw(other, 0x302, data);                 // a position-force command
    send_raw(other, 0x012 | CAN_RTR_FLAG, data);  // the right id, but not a data frame
    send_raw(other, 0x012, data);                 // a motor's answer
    uint8_t rx[16 * RX_PACKET_LEN];
    const size_t n = bus->read_with_timeout(rx, sizeof(rx), 500000);
    assert(n == RX_PACKET_LEN && decode_can_id(rx) == 0x12);
    assert(bus->read_with_timeout(rx, sizeof(rx), 50000) == 0);
    ::close(other);
    assert(bus->close_bounded(500));
    std::printf("  only the motors' answers come in: PASS\n");
}

void test_a_start_where_nothing_answers_sends_one_frame(const std::string& ifname) {
    const int listener = open_can(ifname);
    assert(listener >= 0);
    RtControlLoop loop(arm_on(ifname));
    std::string said;
    try {
        loop.start();
    } catch (const std::runtime_error& e) {
        said = e.what();
    }
    assert(said.find("joint_1 did not answer the first frame on " + ifname) != std::string::npos);
    const std::vector<struct can_frame> seen = read_frames(listener);
    assert(seen.size() == 1);
    assert(seen[0].can_id == 0x7FF && seen[0].data[0] == 1 && seen[0].data[2] == 0xCC);
    ::close(listener);
    std::printf("  a start where nothing answers: one frame on the bus, then refused: PASS\n");
}

void test_another_programs_frame_is_not_a_motors_answer(const std::string& ifname) {
    auto s = arm_motors();
    MotorsOnCan motors(ifname, s);
    RtControlLoop loop(arm_on(ifname));
    loop.start();
    assert(wait_for([&] { return locked(s, [&] { return s->motor[2].mit_frames >= 10; }); }));

    // Motor 2 stops answering. Then another program sends commands to it: frames under the
    // motor's own id, which on a serial board would be read as its answer.
    locked(s, [&] { s->motor[2].silent = true; return 0; });
    assert(wait_for([&] {
        const HealthState h = loop.get_health();
        return h.loop_count > h.motor_last_seen_cycle[1] + 5;
    }));
    const HealthState before = loop.get_health();
    const double q_before = loop.get_joint_state().pos[1];
    const int mit_before = locked(s, [&] { return s->motor[2].mit_frames; });

    const int other = open_can(ifname);
    assert(other >= 0);
    uint8_t frame[30];
    build_mit_frame(frame, 2, 30.0f, 1.0f, 2.0f, 0.0f, 0.0f, MotorLimits{12.5f, 10.0f, 28.0f});
    const CanFrame command = frame_to_can(frame);
    assert(command.id == 2);
    const uint8_t as_state[8] = {0x12, 0xC0, 0x00, 0x7F, 0xF7, 0xFF, 30, 31};   // reads as 6.25 rad, on
    for (int k = 0; k < 20; ++k) {
        send_raw(other, command.id, command.data);
        send_raw(other, 0x002, as_state);
    }
    // They were on the bus: the motor got them.
    assert(wait_for([&] { return locked(s, [&] { return s->motor[2].mit_frames >= mit_before + 40; }); }));
    run_cycles(loop, 10);

    const HealthState after = loop.get_health();
    assert(after.motor_last_seen_cycle[1] == before.motor_last_seen_cycle[1]);   // not heard
    assert(loop.get_joint_state().pos[1] == q_before);                          // not moved
    assert(!after.comm_loss);                                                   // the others answer
    ::close(other);
    assert(loop.stop());
    std::printf("  another program's frame to a motor is not that motor's answer: PASS\n");
}

void test_another_programs_frames_do_not_keep_a_dead_bus_alive(const std::string& ifname) {
    auto s = arm_motors();
    MotorsOnCan motors(ifname, s);
    RtControlLoop loop(arm_on(ifname));
    loop.start();
    assert(wait_for([&] { return locked(s, [&] { return s->motor[6].mit_frames >= 10; }); }));

    // Every motor stops answering, and another program keeps sending on the interface.
    locked(s, [&] {
        for (size_t id = 1; id <= 7; ++id) s->motor[id].silent = true;
        return 0;
    });
    assert(wait_for([&] { return loop.get_health().consecutive_empty_cycles >= 3; }));
    const uint64_t rx_before = loop.get_health().total_rx_bytes;
    const int other = open_can(ifname);
    assert(other >= 0);
    const uint8_t as_state[8] = {0x12, 0xC0, 0x00, 0x7F, 0xF7, 0xFF, 30, 31};
    const uint8_t refresh[8] = {0x01, 0x00, 0xCC, 0, 0, 0, 0, 0};
    assert(wait_for([&] {
        for (uint32_t id = 1; id <= 7; ++id) send_raw(other, id, as_state);
        send_raw(other, 0x7FF, refresh);
        return loop.get_health().comm_loss;
    }));
    const HealthState h = loop.get_health();
    assert(h.total_rx_bytes == rx_before);   // nothing of it was read as an answer
    ::close(other);
    assert(loop.stop());
    std::printf("  another program's frames do not keep a dead bus alive: comm loss after 50 cycles: PASS\n");
}

void test_the_loop_runs_an_arm_on_the_interface(const std::string& ifname) {
    auto s = arm_motors();
    MotorsOnCan motors(ifname, s);
    RtControlLoop loop(arm_on(ifname));
    loop.start();
    assert(loop.start_gap_ms() > 0.0 && loop.start_gap_ms() <= 300.0);

    // Joints on and commanded, nothing written to a motor.
    assert(wait_for([&] {
        return locked(s, [&] {
            for (size_t id = 1; id <= 6; ++id) {
                if (s->motor[id].code != 1 || s->motor[id].mit_frames < 10) return false;
            }
            return true;
        });
    }));
    locked(s, [&] {
        for (size_t id = 1; id <= 7; ++id) {
            assert(s->motor[id].mode_writes == 0 && s->motor[id].saves == 0 && s->motor[id].set_zeros == 0);
        }
        return 0;
    });

    // The gripper's stops are known: the loop puts its motor in the position mode.
    loop.set_gripper_range(1.0, -4.2);
    loop.command_gripper(0.5);
    loop.set_gripper_drive(GripperDrive::POSITION);
    assert(wait_for([&] { return loop.gripper_ctrl_mode() == 4; }));
    assert(wait_for([&] { return locked(s, [&] { return s->motor[7].ctrl_mode == 4 && s->motor[7].has_emit; }); }));

    // A stop sets it back, in the motor's memory only.
    assert(loop.stop());
    locked(s, [&] {
        assert(s->motor[7].ctrl_mode == 1 && s->motor[7].saves == 0);
        return 0;
    });
    std::printf("  the loop runs an arm on the interface, mode 4 and back: PASS\n");
}

void test_a_killed_run_is_set_back_at_the_next_start(const std::string& ifname) {
    auto s = arm_motors();
    // As a killed run leaves it: the gripper motor on, in the position mode.
    s->motor[7].ctrl_mode = 4;
    s->motor[7].code = 1;
    MotorsOnCan motors(ifname, s);
    RtLoopConfig cfg = arm_on(ifname);
    cfg.gripper_mit_at_start = true;   // the caller read mode 4 from the motor
    RtControlLoop loop(cfg);
    loop.start();
    assert(wait_for([&] { return locked(s, [&] { return s->motor[7].ctrl_mode == 1 && s->motor[7].mit_frames > 0; }); }));
    locked(s, [&] {
        assert(s->motor[7].disables >= 1 && s->motor[7].saves == 0 && s->motor[7].frames_in_wrong_mode == 0);
        return 0;
    });
    assert(loop.stop());
    std::printf("  a gripper left in the position mode is set back at the start: PASS\n");
}

}  // namespace

int main() {
    const char* named = std::getenv("TRLC_TEST_VCAN");
    const std::string ifname = named && *named ? named : "vcan0";
    std::printf("test_can_bus\n");
    if (ifname.rfind("vcan", 0) != 0) {
        std::fprintf(stderr, "  %s is not a virtual CAN interface (vcan...). This test sends commands: refused.\n",
                     ifname.c_str());
        return 2;
    }
    const char* named_down = std::getenv("TRLC_TEST_VCAN_DOWN");
    const std::string down = named_down && *named_down ? named_down : "vcan_down";
    const char* required = std::getenv("TRLC_TEST_VCAN_REQUIRED");
    const bool must_run = required && *required && std::string(required) != "0";
    const int probe = open_can(ifname);
    if (probe < 0) {
        std::printf("  no virtual CAN interface %s on this machine: %s (see the top of this file)\n",
                    ifname.c_str(), must_run ? "FAILED, it is required here" : "SKIPPED");
        return must_run ? 1 : 77;
    }
    ::close(probe);
    if (down.rfind("vcan", 0) != 0 || ::if_nametoindex(down.c_str()) == 0) {
        std::fprintf(stderr, "  %s exists but the interface that is down (%s) does not: make both (see the "
                             "top of this file)\n", ifname.c_str(), down.c_str());
        return 1;
    }
    test_a_frame_goes_out_and_the_answer_comes_in(ifname);
    test_an_interface_that_is_down_is_refused_at_the_start(down);
    test_only_the_motors_answers_come_in(ifname);
    test_a_start_where_nothing_answers_sends_one_frame(ifname);
    test_another_programs_frame_is_not_a_motors_answer(ifname);
    test_another_programs_frames_do_not_keep_a_dead_bus_alive(ifname);
    test_the_loop_runs_an_arm_on_the_interface(ifname);
    test_a_killed_run_is_set_back_at_the_next_start(ifname);
    std::printf("test_can_bus: all PASS\n");
    return 0;
}

#endif  // __linux__
