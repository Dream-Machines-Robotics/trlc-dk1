// What one arm can differ from another in, as data of the loop's config: the bus
// it is on, its motors' ranges, how it is switched on, where its gripper's stops
// are and who finds them. The loop runs against seven motors in memory
// (fake_motors.h): no device, no pty.
//
// Nothing here waits a fixed time: every wait polls for the state it needs until
// a deadline that only a broken loop reaches.

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

#include "control_loop.h"
#include "fake_motors.h"

using namespace trlc;
using namespace trlc_test;

static bool wait_for(const std::function<bool()>& cond, int timeout_ms = 20000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (cond()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));  // sleep-ok: poll
    }
    return cond();
}

template <typename F>
static auto locked(const std::shared_ptr<Shared>& s, F f) {
    std::lock_guard<std::mutex> g(s->mu);
    return f();
}

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

// An arm whose motors sit on a CAN adapter, are already in MIT mode, have a CAN
// timeout, may be a turn off, and whose gripper stops the caller finds.
static RtLoopConfig can_arm_config() {
    RtLoopConfig cfg = dk1_config();
    cfg.transport = "socketcan";   // never opened: the fake bus is handed in
    cfg.serial_port = "can_fake";
    cfg.write_joint_mode_on_start = false;
    cfg.clear_errors_on_start = true;
    cfg.wrap_start_position = true;
    cfg.gripper_home_at_start = false;
    cfg.gripper_mode_on_stop = 1;
    cfg.disable_torque_on_disconnect = false;
    for (auto& m : cfg.motors) {
        if (m.type == MotorType::DM4340) m.dq_max = 10.0f;  // these motors' own speed range
    }
    return cfg;
}

static std::shared_ptr<Shared> can_arm_motors() {
    auto s = std::make_shared<Shared>();
    for (int id = 1; id <= 3; ++id) s->motor[static_cast<size_t>(id)].lim = {12.5f, 10.0f, 28.0f};
    return s;
}

// --- 1. The two wire formats carry the same frame -----------------------------

static void test_frame_and_packet_round_trip() {
    uint8_t frame[30];
    build_mit_frame(frame, 5, 20.0f, 1.0f, 0.25f, 0.0f, 1.5f, get_limits(MotorType::DM4310));
    const CanFrame f = frame_to_can(frame);
    assert(f.id == 5);
    assert(std::memcmp(f.data, frame + 21, 8) == 0);

    build_emit_frame(frame, 7, -1.5f, 3000.0f, 1058.0f);
    assert(frame_to_can(frame).id == 0x307);
    build_refresh_frame(frame, 3);
    assert(frame_to_can(frame).id == 0x7FF);

    // A motor's reply as a CAN frame comes out of the parser as the packet a serial
    // board would have sent, and decodes to the same state.
    CanFrame reply;
    reply.id = 0x15;
    const MotorLimits lim = get_limits(MotorType::DM4310);
    const uint16_t q = float_to_uint(0.5f, -lim.q_max, lim.q_max, 16);
    reply.data[0] = 0x15;   // id 5, state code 1 (on)
    reply.data[1] = q >> 8;
    reply.data[2] = q & 0xFF;
    uint8_t packet[RX_PACKET_LEN];
    can_to_packet(reply, packet);
    PacketParser parser;
    parser.feed(packet, sizeof(packet));
    std::vector<std::array<uint8_t, RX_PACKET_LEN>> out;
    assert(parser.extract(out) == 1);
    assert(decode_cmd(out[0].data()) == 0x11);
    assert(decode_can_id(out[0].data()) == 0x15);
    assert(decode_motor_status(out[0].data()).err == 1);
    assert(near(decode_motor_state(out[0].data(), lim).q, 0.5, 1e-3));
    std::printf("  frame and packet round trip: PASS\n");
}

static void test_transport_names() {
    assert(make_motor_bus("serial") != nullptr);
    assert(make_motor_bus("") != nullptr);
    bool threw = false;
    try { make_motor_bus("ethernet"); } catch (const std::invalid_argument&) { threw = true; }
    assert(threw);
    std::printf("  transport names: PASS\n");
}

// --- 2. A DK1 starts as it always did, on any bus -----------------------------

static void test_default_arm_homes_its_gripper_in_start() {
    auto s = dk1_motors();
    RtControlLoop loop(dk1_config(), std::make_unique<FakeMotorBus>(s));
    loop.start();
    assert(loop.gripper_drive() == GripperDrive::POSITION);
    // The joints got MIT written and were switched on, the gripper was homed: its
    // zero is stored in the motor and it runs in mode 4.
    locked(s, [&] {
        for (size_t id = 1; id <= 6; ++id) {
            assert(s->motor[id].mode_writes == 1 && s->motor[id].ctrl_mode == 1);
            assert(s->motor[id].clears == 0);
        }
        assert(s->motor[7].set_zeros == 1);
        assert(s->motor[7].ctrl_mode == 4);
        return 0;
    });
    assert(wait_for([&] { return locked(s, [&] { return s->motor[7].has_emit && s->motor[1].has_mit; }); }));
    loop.command_gripper(1.0);
    assert(wait_for([&] { return locked(s, [&] { return near(s->motor[7].emit_pos, -4.7, 1e-4); }); }));
    locked(s, [&] {
        assert(s->motor[7].emit_vel == 3000);                           // 30 rad/s x 100
        assert(s->motor[7].emit_current == static_cast<uint16_t>(1.0 / 0.945 * 1000.0));
        assert(s->motor[7].frames_in_wrong_mode == 0);
        return 0;
    });
    assert(loop.stop());
    // Released at stop (its default), and the gripper's mode is left alone.
    locked(s, [&] {
        assert(s->motor[7].ctrl_mode == 4);
        for (size_t id = 1; id <= 7; ++id) assert(s->motor[id].code == 0);
        return 0;
    });
    std::printf("  default arm homes its gripper in start: PASS\n");
}

// --- 3. An arm described as data ----------------------------------------------

static void test_described_arm_start_writes_nothing_to_its_motors() {
    auto s = can_arm_motors();
    locked(s, [&] {
        for (size_t id = 1; id <= 7; ++id) s->motor[id].code = 0xD;   // CAN timeout ran out
        s->motor[3].code = 1;        // still on from an earlier run, holding the arm
        s->motor[1].pos = 6.5832f;   // 0.3 rad, one turn up
        s->motor[7].pos = -6.0f;     // the gripper, one turn down
        s->motor[2].vel = 4.0f;      // only read right with the motor's own speed range
        return 0;
    });
    RtLoopConfig cfg = can_arm_config();
    RtControlLoop loop(cfg, std::make_unique<FakeMotorBus>(s));
    loop.start();

    // Every motor's fault was cleared and it is on. The motor that was on got no
    // clear. Nothing was written to a register, no zero was stored, nothing was saved.
    locked(s, [&] {
        assert(s->device == "can_fake");
        for (size_t id = 1; id <= 7; ++id) {
            const FakeMotor& m = s->motor[id];
            assert(m.code == 1 && (id == 3 ? m.clears == 0 : m.clears >= 1));
            assert(m.mode_writes == 0 && m.set_zeros == 0 && m.saves == 0 && m.ctrl_mode == 1);
        }
        return 0;
    });
    // Positions count from the turn the motor is in, and speed reads in its own range.
    const JointState js = loop.get_joint_state();
    assert(near(js.pos[0], 6.5832 - 2 * M_PI, 2e-3));
    assert(near(js.vel[1], 4.0, 0.01));
    assert(near(loop.get_gripper_motor_state().pos, -6.0 + 2 * M_PI, 2e-3));

    // The joints are held where they are: the motor gets its own count back.
    assert(wait_for([&] { return locked(s, [&] { return s->motor[1].has_mit && s->motor[7].has_mit; }); }));
    locked(s, [&] {
        assert(near(s->motor[1].mit_q, 6.5832, 2e-3));
        assert(near(s->motor[1].mit_kp, cfg.default_kp[0], 0.2));
        // The gripper rests: it is fed frames (its CAN timeout), with no torque in them.
        const FakeMotor& g = s->motor[7];
        assert(g.mit_kp == 0.0f && g.mit_kd == 0.0f && near(g.mit_tau, 0.0, 0.01) && near(g.mit_dq, 0.0, 0.02));
        assert(g.emit_frames == 0);
        return 0;
    });
    assert(loop.gripper_drive() == GripperDrive::REST);
    assert(loop.gripper_ctrl_mode() == -1);
    assert(loop.stop());
    // Still nothing written: the gripper never left MIT, so stop() restores nothing.
    locked(s, [&] {
        assert(s->motor[7].mode_writes == 0 && s->motor[7].disables == 0);
        for (size_t id = 1; id <= 6; ++id) assert(s->motor[id].code == 1);   // left on: not parked
        return 0;
    });
    std::printf("  described arm: start writes nothing to its motors: PASS\n");
}

// A run that was killed left the gripper motor on and in mode 4. The caller read that
// and says so: the motor is switched off and back in MIT before anything else reaches it.
static void test_gripper_found_in_another_mode_is_set_back_at_start() {
    auto s = can_arm_motors();
    locked(s, [&] {
        s->motor[7].ctrl_mode = 4;
        s->motor[7].code = 1;
        return 0;
    });
    RtLoopConfig cfg = can_arm_config();
    cfg.gripper_mit_at_start = true;
    RtControlLoop loop(cfg, std::make_unique<FakeMotorBus>(s));
    loop.start();
    locked(s, [&] {
        const FakeMotor& g = s->motor[7];
        assert(g.ctrl_mode == 1 && g.code == 1 && g.disables == 1);
        assert(g.mode_writes >= 1 && g.saves == 0 && g.set_zeros == 0);
        for (size_t id = 1; id <= 6; ++id) assert(s->motor[id].mode_writes == 0);
        return 0;
    });
    assert(loop.gripper_ctrl_mode() == 1);
    assert(wait_for([&] { return locked(s, [&] { return s->motor[7].has_mit; }); }));
    locked(s, [&] { assert(s->motor[7].frames_in_wrong_mode == 0); return 0; });
    const int writes = locked(s, [&] { return s->motor[7].mode_writes; });
    assert(loop.stop());
    // Already in the mode it is left in: stop() writes nothing more.
    locked(s, [&] { assert(s->motor[7].mode_writes == writes && s->motor[7].ctrl_mode == 1); return 0; });

    // A motor that does not take the mode fails the start, with every motor off.
    auto deaf = can_arm_motors();
    locked(deaf, [&] { deaf->motor[7].ctrl_mode = 4; deaf->motor[7].ignores_mode_writes = true; return 0; });
    RtControlLoop second(cfg, std::make_unique<FakeMotorBus>(deaf));
    bool threw = false;
    try {
        second.start();
    } catch (const std::runtime_error& e) {
        threw = std::string(e.what()).find("did not take control mode 1") != std::string::npos;
    }
    assert(threw);
    locked(deaf, [&] { for (size_t id = 1; id <= 7; ++id) assert(deaf->motor[id].code == 0); return 0; });
    std::printf("  a gripper found in another mode is set back at start: PASS\n");
}

static void test_gripper_stops_found_by_the_caller_then_position_mode() {
    auto s = can_arm_motors();
    RtLoopConfig cfg = can_arm_config();
    cfg.command_timeout_s = 0.05;
    cfg.max_gripper_torque_nm = 0.6;
    RtControlLoop loop(cfg, std::make_unique<FakeMotorBus>(s));
    loop.start();

    // Pushing with a speed and a damping only, as a caller does to find a stop.
    loop.set_gripper_drive(GripperDrive::MIT);
    std::atomic<bool> feeding{true};
    std::thread feeder([&] {
        while (feeding.load()) {
            loop.command_gripper_mit(0.0, 0.25, 0.0, 3.0, 5.0);   // 5 Nm asked: capped at the force setting
            std::this_thread::sleep_for(std::chrono::milliseconds(2));  // sleep-ok: the caller's command rate
        }
    });
    assert(wait_for([&] { return locked(s, [&] { return near(s->motor[7].mit_dq, 3.0, 0.02); }); }));
    locked(s, [&] {
        assert(near(s->motor[7].mit_kd, 0.25, 0.01) && s->motor[7].mit_kp == 0.0f);
        assert(near(s->motor[7].mit_tau, 0.6, 0.01));
        return 0;
    });
    // The caller stops commanding (it died): the gripper rests by itself.
    feeding.store(false);
    feeder.join();
    assert(wait_for([&] { return locked(s, [&] { return near(s->motor[7].mit_dq, 0.0, 0.02) && s->motor[7].mit_kd == 0.0f; }); }));
    locked(s, [&] { assert(s->motor[7].mode_writes == 0); return 0; });

    // The stops are known: position with a force limit, as on a DK1.
    loop.set_gripper_range(1.0, -4.2);
    loop.command_gripper(0.5);
    loop.set_gripper_drive(GripperDrive::POSITION);
    assert(wait_for([&] { return loop.gripper_ctrl_mode() == 4; }));
    assert(wait_for([&] {
        return locked(s, [&] {
            return s->motor[7].mode_writes == 3 && s->motor[7].has_emit && near(s->motor[7].emit_pos, -1.6, 1e-4);
        });
    }));
    locked(s, [&] {
        const FakeMotor& g = s->motor[7];
        assert(g.ctrl_mode == 4 && g.mode_writes == 3 && g.saves == 0 && g.set_zeros == 0);
        assert(g.emit_vel == 3000);
        assert(g.emit_current == static_cast<uint16_t>(0.6 / 0.945 * 1000.0));
        return 0;
    });
    locked(s, [&] { s->motor[7].pos = -1.6f; return 0; });
    assert(wait_for([&] { return near(loop.get_gripper_state().pos, 0.5, 1e-3); }));

    // Back to rest and to position again: the mode follows each time.
    loop.set_gripper_drive(GripperDrive::REST);
    assert(wait_for([&] { return loop.gripper_ctrl_mode() == 1; }));
    loop.set_gripper_drive(GripperDrive::POSITION);
    assert(wait_for([&] { return loop.gripper_ctrl_mode() == 4; }));

    // stop(): the gripper is switched off and back in MIT, the joints stay on.
    assert(loop.stop());
    locked(s, [&] {
        const FakeMotor& g = s->motor[7];
        assert(g.ctrl_mode == 1 && g.code == 0 && g.disables == 1 && g.saves == 0);
        for (size_t id = 1; id <= 6; ++id) assert(s->motor[id].code == 1 && s->motor[id].mode_writes == 0);
        return 0;
    });
    assert(loop.gripper_ctrl_mode() == 1);
    std::printf("  gripper stops found by the caller, then position mode: PASS\n");
}

static void test_wrapped_gripper_position_is_sent_in_the_motors_count() {
    auto s = can_arm_motors();
    locked(s, [&] { s->motor[7].pos = 7.0f; return 0; });   // reads 7.0 - 2 pi = 0.7168
    RtControlLoop loop(can_arm_config(), std::make_unique<FakeMotorBus>(s));
    loop.start();
    loop.set_gripper_range(0.7, -4.5);
    loop.set_gripper_drive(GripperDrive::POSITION);
    assert(wait_for([&] { return locked(s, [&] { return s->motor[7].has_emit; }); }));
    locked(s, [&] { assert(near(s->motor[7].emit_pos, 0.7 + 2 * M_PI, 1e-4)); return 0; });
    assert(loop.stop());
    std::printf("  wrapped gripper position is sent in the motor's count: PASS\n");
}

static void test_motor_that_does_not_switch_on_fails_the_start() {
    auto s = can_arm_motors();
    locked(s, [&] { s->motor[3].code = 8; s->motor[3].fault_stays = true; return 0; });   // over-voltage
    RtControlLoop loop(can_arm_config(), std::make_unique<FakeMotorBus>(s));
    std::string what;
    try { loop.start(); } catch (const std::runtime_error& e) { what = e.what(); }
    assert(what.find("joint_3") != std::string::npos);
    assert(what.find("did not switch on, state code 0x8") != std::string::npos);
    // The joints that did switch on were switched off again.
    locked(s, [&] { for (size_t id : {1u, 2u, 4u, 5u, 6u}) assert(s->motor[id].code == 0); return 0; });
    assert(!loop.is_running());
    std::printf("  a motor that does not switch on fails the start: PASS\n");
}

// On a CAN interface every program's frames are read by all. A frame under a motor's own id
// is one that somebody sent TO the motor, so it says nothing about the motor: a joint that
// is silent stays missing, whatever another program sends it. A serial board hands on only
// what the motors send, and there either id is taken, as a DK1's start always did.
static void test_a_frame_sent_to_a_motor_is_not_its_answer_on_can() {
    CanFrame to_motor_2;   // what motor 2 would answer (on, at position 0), but under id 2
    to_motor_2.id = 2;
    const uint8_t state[8] = {0x12, 0x80, 0x00, 0x7F, 0xF7, 0xFF, 30, 31};
    std::memcpy(to_motor_2.data, state, 8);
    for (const char* transport : {"socketcan", "serial"}) {
        auto s = can_arm_motors();
        locked(s, [&] {
            s->motor[2].silent = true;
            s->other_program_after = 2;
            s->other_program_frame = to_motor_2;
            return 0;
        });
        RtLoopConfig cfg = can_arm_config();
        cfg.transport = transport;
        cfg.min_motors_required = 6;
        RtControlLoop loop(cfg, std::make_unique<FakeMotorBus>(s));
        std::string what;
        try { loop.start(); } catch (const std::runtime_error& e) { what = e.what(); }
        if (loop.is_running()) loop.stop();
        const bool missing = what.find("only 5/6 arm motors responded") != std::string::npos &&
                             what.find("MISSING: joint_2") != std::string::npos;
        assert(missing == (std::string(transport) == "socketcan"));
    }
    std::printf("  a frame sent to a motor is not its answer on CAN: PASS\n");
}

static void test_silent_gripper_fails_the_start() {
    auto s = can_arm_motors();
    locked(s, [&] { s->motor[7].silent = true; return 0; });
    RtControlLoop loop(can_arm_config(), std::make_unique<FakeMotorBus>(s));
    std::string what;
    try { loop.start(); } catch (const std::runtime_error& e) { what = e.what(); }
    assert(what.find("gripper motor") != std::string::npos && what.find("did not answer") != std::string::npos);
    locked(s, [&] { for (size_t id = 1; id <= 6; ++id) assert(s->motor[id].code == 0); return 0; });
    std::printf("  a silent gripper fails the start: PASS\n");
}

// Motors that were on before the start and carry the arm: a start that fails leaves
// them on, whichever way it fails.
static void test_failed_start_can_leave_the_motors_on() {
    for (int way = 0; way < 3; ++way) {
        auto s = can_arm_motors();
        locked(s, [&] {
            for (size_t id = 1; id <= 7; ++id) s->motor[id].code = 1;
            if (way == 0) { s->motor[3].code = 8; s->motor[3].fault_stays = true; }
            if (way == 1) s->motor[7].silent = true;
            if (way == 2) { s->motor[7].ctrl_mode = 4; s->motor[7].ignores_mode_writes = true; }
            return 0;
        });
        RtLoopConfig cfg = can_arm_config();
        cfg.keep_on_after_failed_start = true;
        cfg.gripper_mit_at_start = way == 2;
        RtControlLoop loop(cfg, std::make_unique<FakeMotorBus>(s));
        bool failed = false;
        try { loop.start(); } catch (const std::runtime_error&) { failed = true; }
        assert(failed && !loop.is_running());
        locked(s, [&] {
            for (size_t id = 1; id <= 6; ++id) {
                if (way == 0 && id == 3) continue;
                assert(s->motor[id].code == 1 && s->motor[id].disables == 0);
            }
            return 0;
        });
    }
    std::printf("  a failed start can leave the motors on: PASS\n");
}

// --- 4. Gravity torque per joint ----------------------------------------------

static std::string write_pendulum_model() {
    const char* tmp = std::getenv("TMPDIR");
    std::string path = std::string(tmp && *tmp ? tmp : "/tmp") + "/trlc_pendulumXXXXXX";
    const int fd = mkstemp(path.data());
    assert(fd >= 0);
    close(fd);
    std::ofstream f(path);
    // Six hinges in a chain, each with a mass off its axis: every joint carries gravity.
    f << "<mujoco><worldbody>";
    for (int i = 0; i < 6; ++i) {
        f << "<body pos='0.1 0 0'><joint type='hinge' axis='0 1 0'/>"
             "<inertial pos='0.1 0 0' mass='1' diaginertia='0.01 0.01 0.01'/>";
    }
    for (int i = 0; i < 6; ++i) f << "</body>";
    f << "</worldbody></mujoco>";
    return path;
}

static std::array<float, 6> gravity_torques_sent(const std::array<double, 6>& joint_scale) {
    auto s = can_arm_motors();
    RtLoopConfig cfg = can_arm_config();
    const std::string model = write_pendulum_model();
    cfg.model_path = model;
    cfg.gravity_comp_joint_scale = joint_scale;
    RtControlLoop loop(cfg, std::make_unique<FakeMotorBus>(s));
    loop.start();
    assert(wait_for([&] { return locked(s, [&] { return s->motor[6].has_mit; }); }));
    std::array<float, 6> tau = {};
    locked(s, [&] { for (size_t i = 0; i < 6; ++i) tau[i] = s->motor[i + 1].mit_tau; return 0; });
    assert(loop.stop());
    std::remove(model.c_str());
    return tau;
}

static void test_gravity_torque_scales_per_joint() {
    const auto plain = gravity_torques_sent({1, 1, 1, 1, 1, 1});
    const auto scaled = gravity_torques_sent({1.0, 1.2, 1.1, 0.5, 1.0, 0.0});
    const double scale[6] = {1.0, 1.2, 1.1, 0.5, 1.0, 0.0};
    for (size_t i = 0; i < 6; ++i) {
        assert(std::fabs(plain[i]) > 0.05);   // the model does load every joint
        // One step of the 12-bit torque field is 0.014 Nm (DM4340) or 0.005 Nm (DM4310).
        assert(near(scaled[i], plain[i] * scale[i], 0.03));
    }
    std::printf("  gravity torque scales per joint: PASS\n");
}

int main() {
    std::printf("test_arm_capabilities\n");
    test_frame_and_packet_round_trip();
    test_transport_names();
    test_default_arm_homes_its_gripper_in_start();
    test_described_arm_start_writes_nothing_to_its_motors();
    test_gripper_found_in_another_mode_is_set_back_at_start();
    test_gripper_stops_found_by_the_caller_then_position_mode();
    test_wrapped_gripper_position_is_sent_in_the_motors_count();
    test_motor_that_does_not_switch_on_fails_the_start();
    test_a_frame_sent_to_a_motor_is_not_its_answer_on_can();
    test_silent_gripper_fails_the_start();
    test_failed_start_can_leave_the_motors_on();
    test_gravity_torque_scales_per_joint();
    std::printf("ALL PASS\n");
    return 0;
}
