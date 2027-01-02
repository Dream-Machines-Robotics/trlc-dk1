// What keeps a start and a dead bus safe on an arm that names it, and that a DK1 has none
// of it:
//  - a joint outside its range at the start (start_limit_slack): refused before anything is
//    driven, and inside the slack it goes to its limit at the slew rate, never in a step.
//    The turn a joint is read in is the one its range is in (wrap_start_position).
//  - a bus on which nothing answers (unanswered_frame_limit): one frame at a start, and
//    never more than the limit in a row while the loop runs or stops.
//  - an adapter that takes no frame at comm loss (comm_loss_disable_retries).
//  - a gravity model that does not load (require_gravity_model), and a gripper homing that
//    an arm with a CAN timeout or on a CAN interface must not get.
//
// The loop runs on a virtual clock against scripted motors (virtual_rig.h). A test ends the
// loop at a set cycle: the script holds the loop's thread there until stop() has been
// called, so the frames on the bus are the same on every run.
#if !defined(__linux__)
#include <cstdio>
int main() {
    std::printf("test_arm_start_safety: skipped, Linux only\n");
    return 0;
}
#else

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "virtual_rig.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kCount = 25.0 / 65535.0;   // one count of a motor's position, rad
constexpr int kLimit = 9;
constexpr double kStep = 0.008;             // this arm's slew step, rad a cycle

std::vector<MotorDescriptor> seven_motors() {
    std::vector<MotorDescriptor> out;
    const MotorType types[7] = {MotorType::DM4340, MotorType::DM4340, MotorType::DM4340, MotorType::DM4310,
                                MotorType::DM4310, MotorType::DM4310, MotorType::DM4310};
    for (int i = 0; i < 7; ++i) {
        MotorDescriptor m;
        m.name = i < 6 ? "joint_" + std::to_string(i + 1) : "gripper";
        m.type = types[i];
        m.slave_id = static_cast<uint16_t>(i + 1);
        m.master_id = static_cast<uint16_t>(0x11 + i);
        out.push_back(m);
    }
    return out;
}

// A DK1: every field at its default, but what a test machine needs.
RtLoopConfig dk1() {
    RtLoopConfig cfg;
    cfg.serial_port = "scripted";
    cfg.label = "left";
    cfg.rt_use_mlockall = false;
    cfg.rt_priority = 0;
    cfg.open_settle_ms = 0;
    cfg.motors = seven_motors();
    return cfg;
}

// An arm that names all of it: the ranges of a YAM Ultra, motors with a CAN timeout that
// their maker set up, a bus whose adapter jams.
RtLoopConfig careful_arm() {
    RtLoopConfig cfg = dk1();
    cfg.write_joint_mode_on_start = false;
    cfg.clear_errors_on_start = true;
    cfg.wrap_start_position = true;
    cfg.gripper_home_at_start = false;
    cfg.gripper_mode_on_stop = 1;
    cfg.disable_torque_on_disconnect = false;
    cfg.max_start_gap_ms = 300;
    cfg.joint_pos_limits = {-2.61799, 3.14159, 0.0, 3.66519, 0.0, 3.14159,
                            -1.69297, 1.5708, -1.5708, 1.5708, -2.0944, 2.0944};
    cfg.limit_buffer = 0.0;
    cfg.max_pos_delta_per_cycle = {kStep, kStep, kStep, kStep, kStep, kStep};
    cfg.start_limit_slack = 0.1;
    cfg.unanswered_frame_limit = kLimit;
    cfg.comm_loss_disable_retries = 25;
    return cfg;
}

void fresh_motors() {
    board::reset();
    vclock::at_cycle_end = nullptr;
    for (int id = 1; id <= 3; ++id) {
        board::motor[id].dq_max = 8.0f;
        board::motor[id].tau_max = 28.0f;
    }
}

const uint8_t kFf7[7] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

bool is_special(const board::Sent& s, uint8_t last) {
    return s.can_id < 0x100 && std::memcmp(s.data, kFf7, 7) == 0 && s.data[7] == last;
}

bool is_mit(const board::Sent& s) {
    const bool special = std::memcmp(s.data, kFf7, 7) == 0 && s.data[7] >= 0xFB;
    return s.can_id >= 1 && s.can_id <= 7 && !special;
}

int to_motor(const board::Sent& s) { return s.can_id == 0x7FF ? s.data[0] : static_cast<int>(s.can_id & 0xFF); }

int count_special(uint8_t last, int motor = 0, bool loop_thread_only = false) {
    int n = 0;
    for (const auto& s : board::sent) {
        if (!is_special(s, last)) continue;
        if (motor != 0 && to_motor(s) != motor) continue;
        if (loop_thread_only && !s.from_loop_thread) continue;
        ++n;
    }
    return n;
}

// The angles the MIT frames to one joint ask for, as the motor counts them.
std::vector<double> targets(int id) {
    std::vector<double> out;
    for (const auto& s : board::sent) {
        if (!is_mit(s) || to_motor(s) != id) continue;
        const uint16_t q = static_cast<uint16_t>((s.data[0] << 8) | s.data[1]);
        out.push_back(uint_to_float(q, -12.5f, 12.5f, 16));
    }
    return out;
}

// No frame asks for more than one slew step away from where the joint was measured (the
// first) or from the frame before it. Two counts of rounding.
void assert_no_step(int id, double measured, double step) {
    const std::vector<double> t = targets(id);
    assert(!t.empty());
    const double tol = 2.0 * kCount + 1e-9;
    assert(std::fabs(t[0] - measured) <= step + tol);
    for (size_t k = 1; k < t.size(); ++k) assert(std::fabs(t[k] - t[k - 1]) <= step + tol);
}

// The same angles with the cycle each frame was sent in.
std::vector<std::pair<int, double>> targets_by_cycle(int id) {
    std::vector<std::pair<int, double>> out;
    for (const auto& s : board::sent) {
        if (!is_mit(s) || to_motor(s) != id) continue;
        const uint16_t q = static_cast<uint16_t>((s.data[0] << 8) | s.data[1]);
        out.emplace_back(s.cycle, uint_to_float(q, -12.5f, 12.5f, 16));
    }
    return out;
}

// A joint got no command in the cycles `from` to `to`. The first one after that asks for no
// more than the acceleration guard allows from rest, and the speed then grows no faster than
// the guard allows. Two counts of rounding, as each of the three angles of a change of speed
// is rounded.
void assert_goes_on_from_rest(int id, int from, int to, double accel) {
    const std::vector<std::pair<int, double>> t = targets_by_cycle(id);
    const double tol = 2.0 * kCount + 1e-9;
    size_t first = 0;
    for (size_t k = 0; k < t.size(); ++k) {
        assert(t[k].first < from || t[k].first > to);
        if (first == 0 && t[k].first > to) first = k;
    }
    assert(first >= 2 && first + 8 < t.size());
    assert(t[first - 1].first < from);
    assert(std::fabs(t[first - 1].second - t[first - 2].second) > accel + tol);   // it was moving
    assert(std::fabs(t[first].second - t[first - 1].second) <= accel + tol);
    for (size_t k = first + 1; k < first + 8; ++k) {
        const double before = std::fabs(t[k - 1].second - t[k - 2].second);
        assert(std::fabs(t[k].second - t[k - 1].second) <= before + accel + tol);
    }
}

// The longest run of frames in a row that no motor answered, and the frames in all.
struct Runs {
    int longest = 0;
    int after = 0;   // frames from `from_cycle` on
};

Runs frames_without_answer(const bool* silent, int from_cycle = 1 << 30) {
    Runs r;
    int run = 0;
    for (const auto& s : board::sent) {
        const int m = to_motor(s);
        const bool unanswered = s.cycle >= from_cycle || (m >= 1 && m <= 7 && silent[m]);
        run = unanswered ? run + 1 : 0;
        if (run > r.longest) r.longest = run;
        if (s.cycle >= from_cycle) ++r.after;
    }
    return r;
}

struct Outcome {
    bool started = false;
    bool invalid = false;       // refused as a wrong config, before the bus was opened
    std::string refused;
    bool comm_loss = false;
    std::array<double, 6> pos = {};
    size_t sent_before_stop = 0;
};

// The loop of the run that is going on, for a script that commands it.
RtControlLoop* running_loop = nullptr;

// Start, run to the end of cycle `cycles`, stop. `script` runs at the end of every cycle,
// in the loop's thread.
Outcome run(const RtLoopConfig& cfg, int cycles, const std::function<void(int)>& script = nullptr) {
    assert(cycles >= 12);   // a start waits for the first cycle after the ten of the warm-up
    Outcome o;
    RtControlLoop loop(cfg);
    running_loop = &loop;
    std::atomic<bool> reached{false};
    vclock::at_cycle_end = [&](int c) {
        if (script) script(c);
        if (c == cycles) {
            reached.store(true);
            while (loop.is_running()) vclock::real_pause();   // until stop() asks the thread to end
        }
    };
    try {
        loop.start();
        o.started = true;
    } catch (const std::invalid_argument& e) {
        o.refused = e.what();
        o.invalid = true;
    } catch (const std::runtime_error& e) {
        o.refused = e.what();
    }
    if (o.started) {
        while (!reached.load()) vclock::real_pause();
        // The loop's thread is held in the script: nothing changes under these reads.
        o.comm_loss = loop.get_health().comm_loss;
        o.pos = loop.get_joint_state().pos;
        o.sent_before_stop = board::sent.size();
        loop.stop(2000);
    }
    vclock::at_cycle_end = nullptr;
    running_loop = nullptr;
    return o;
}

bool has(const std::string& text, const char* part) { return text.find(part) != std::string::npos; }

// --- the turn a joint is read in -------------------------------------------------

void test_a_joint_is_read_in_the_turn_its_range_is_in() {
    // Joint 2's range reaches past pi (0 to 3.67 rad). At 3.3 rad it is at 3.3 rad, whether
    // its motor counts that turn or the one below.
    for (const double raw : {3.3, 3.3 - 2.0 * kPi}) {
        fresh_motors();
        board::motor[2].pos = static_cast<float>(raw);
        const Outcome o = run(careful_arm(), 40);
        assert(o.started);
        assert(std::fabs(o.pos[1] - 3.3) < 2.0 * kCount);
        // It is held where it stands: every frame asks for the angle it was measured at.
        for (const double t : targets(2)) assert(std::fabs(t - raw) <= 2.0 * kCount);
        assert_no_step(2, raw, kStep);
    }
    // Joint 1 one count above pi (its range ends at pi): in its range's turn, one count
    // outside, and not a turn below where the clamp would pull it half a radian.
    fresh_motors();
    const double raw = kPi + kCount;
    board::motor[1].pos = static_cast<float>(raw);
    const Outcome o = run(careful_arm(), 40);
    assert(o.started);
    assert(std::fabs(o.pos[0] - raw) < 2.0 * kCount);
    assert_no_step(1, raw, kStep);
    std::printf("  a joint is read in the turn its range is in (3.3 rad, pi plus one count): PASS\n");
}

// --- a joint outside its range at the start --------------------------------------

void test_a_joint_outside_its_range_is_refused_before_anything_is_driven() {
    struct Case {
        int id;
        double raw;
        const char* text;
    };
    // Joint 2 (0 to 3.67 rad) 0.3 rad below and 0.2 rad above, joint 4 (-1.69 to 1.57 rad) above.
    const Case cases[] = {{2, -0.3, "joint_2 stands at -0.30 rad, outside its range (+0.00 to +3.67 rad)"},
                          {2, 3.87, "joint_2 stands at +3.87 rad, outside its range (+0.00 to +3.67 rad)"},
                          {4, 1.75, "joint_4 stands at +1.75 rad, outside its range (-1.69 to +1.57 rad)"}};
    for (const Case& c : cases) {
        for (const bool keep_on : {false, true}) {
            fresh_motors();
            board::motor[c.id].pos = static_cast<float>(c.raw);
            RtLoopConfig cfg = careful_arm();
            cfg.keep_on_after_failed_start = keep_on;
            const Outcome o = run(cfg, 40);
            assert(!o.started && !o.invalid);
            assert(has(o.refused, "Motor initialization failed"));
            assert(has(o.refused, c.text));
            assert(has(o.refused, "Nothing was driven"));
            // Not one command, to any motor, and the loop's thread never ran.
            for (const auto& s : board::sent) assert(!is_mit(s) && !s.from_loop_thread);
            // Left as after any failed start.
            for (int id = 1; id <= 6; ++id) assert(count_special(0xFD, id) == (keep_on ? 0 : 1));
        }
    }
    std::printf("  a joint more than 0.1 rad outside its range: refused, no command sent: PASS\n");
}

void test_a_joint_inside_the_slack_goes_to_its_limit_without_a_step() {
    // 0.08 rad below joint 2's range: it starts, and its target goes to the limit at the
    // slew rate (0.008 rad a cycle), so ten cycles and not one.
    fresh_motors();
    board::motor[2].pos = -0.08f;
    const Outcome o = run(careful_arm(), 60);
    assert(o.started);
    assert_no_step(2, -0.08, kStep);
    const std::vector<double> t = targets(2);
    assert(std::fabs(t.back()) <= 2.0 * kCount);          // at its limit (0 rad) in the end
    assert(std::fabs(t[0] - (-0.08 + kStep)) <= 2.0 * kCount);
    assert(std::fabs(t[5] - (-0.08 + 6 * kStep)) <= 2.0 * kCount);
    std::printf("  a joint 0.08 rad outside its range: to its limit at the slew rate: PASS\n");
}

void test_a_dk1_is_not_checked_and_its_clamp_makes_no_step_either() {
    // A DK1 has no start check of its ranges. A joint inside the 0.05 rad that its clamp
    // keeps free at each end used to get the clamped target in one cycle. Now the target
    // goes there at the slew rate (0.02 rad a cycle on joints 1 to 3).
    fresh_motors();
    board::motor[2].pos = 3.12f;   // range -pi to pi, clamp at 3.0916
    const Outcome o = run(dk1(), 60);
    assert(o.started);
    assert_no_step(2, 3.12, 0.02);
    assert(std::fabs(targets(2).back() - (kPi - 0.05)) <= 2.0 * kCount);
    // Inside its range nothing differs (test_dk1_frames.cpp holds that byte for byte).
    for (const double t : targets(1)) assert(std::fabs(t - 0.1) <= 2.0 * kCount);
    std::printf("  a DK1 joint inside the clamp's margin: no refusal, to the clamp at the slew rate: PASS\n");
}

// --- a bus on which nothing answers -----------------------------------------------

void test_a_silent_bus_gets_one_frame_at_a_start() {
    fresh_motors();
    for (auto& m : board::motor) m.silent = true;
    const Outcome o = run(careful_arm(), 40);
    assert(!o.started);
    assert(has(o.refused, "joint_1 did not answer the first frame on scripted, so nothing more was sent"));
    assert(has(o.refused, "No motor was switched on"));
    assert(board::sent.size() == 1);
    assert(board::sent[0].can_id == 0x7FF && board::sent[0].data[2] == 0xCC);   // a read, no command

    // An arm without the limit (a DK1 on its serial board) goes through its start as before.
    fresh_motors();
    for (auto& m : board::motor) m.silent = true;
    const Outcome dk = run(dk1(), 40);
    assert(!dk.started);
    assert(has(dk.refused, "Motor initialization failed") && !has(dk.refused, "first frame"));
    assert(board::sent.size() > static_cast<size_t>(kLimit));
    std::printf("  a bus where nothing answers: one frame at the start, then refused: PASS\n");
}

void test_one_silent_motor_never_fills_the_limit_and_the_others_are_switched_off() {
    for (int dead = 2; dead <= 7; ++dead) {
        fresh_motors();
        board::motor[dead].silent = true;
        const Outcome o = run(careful_arm(), 40);
        assert(!o.started);
        assert(has(o.refused, "Motor initialization failed") && !has(o.refused, "first frame"));
        bool silent[8] = {};
        silent[dead] = true;
        assert(frames_without_answer(silent).longest <= kLimit);
        for (const auto& s : board::sent) assert(!is_mit(s));
        // The failed start still switches off every joint that answers.
        for (int id = 1; id <= 6; ++id) {
            if (id != dead) assert(count_special(0xFD, id) >= 1);
        }
    }
    std::printf("  one motor silent at a start: refused as before, the others switched off: PASS\n");
}

void test_a_bus_that_goes_silent_gets_nine_more_frames_and_no_switch_off() {
    fresh_motors();
    const auto cut = [](int c) {
        if (c == 30) {
            for (auto& m : board::motor) m.silent = true;   // as the arm's power cut
        }
    };
    RtLoopConfig cfg = careful_arm();
    cfg.disable_torque_on_disconnect = true;   // a stop would send seven more
    const Outcome o = run(cfg, 120, cut);
    assert(o.started && o.comm_loss);          // 50 cycles without an answer
    bool none[8] = {};
    const Runs r = frames_without_answer(none, 30);
    assert(r.after >= 1 && r.after <= kLimit);
    for (const auto& s : board::sent) {
        if (s.cycle >= 30) assert(!is_special(s, 0xFD));   // no switch-off into a dead bus
    }
    // The stop sends nothing either.
    assert(board::sent.size() == o.sent_before_stop);
    std::printf("  the bus goes silent in a run: %d frames after it, none at comm loss or stop: PASS\n", r.after);

    // Stopped right after the cut, before the loop has noticed: the stop's frames count too.
    fresh_motors();
    const Outcome early = run(cfg, 31, cut);
    assert(early.started && !early.comm_loss);
    const Runs e = frames_without_answer(none, 30);
    assert(e.after >= 1 && e.after <= kLimit);
    std::printf("  stopped one cycle after the cut: %d frames after it: PASS\n", e.after);

    // Without the limit (a DK1): the loop sends on until comm loss, then the seven switch-off frames.
    fresh_motors();
    RtLoopConfig free_cfg = careful_arm();
    free_cfg.unanswered_frame_limit = 0;
    const Outcome f = run(free_cfg, 120, cut);
    assert(f.started && f.comm_loss);
    assert(frames_without_answer(none, 30).after > 300);
    assert(count_special(0xFD, 0, true) == 7);
    std::printf("  the same without the limit: the loop sends until comm loss, as before: PASS\n");
}

void test_one_motor_that_goes_silent_does_not_stop_the_commands() {
    for (const int dead : {1, 4, 7}) {
        fresh_motors();
        const Outcome o = run(careful_arm(), 80, [dead](int c) {
            if (c == 30) board::motor[dead].silent = true;
        });
        assert(o.started && !o.comm_loss);
        // Every cycle from the cut to the end still commands every motor.
        std::array<int, 8> commands = {};
        for (const auto& s : board::sent) {
            if (s.cycle >= 31 && s.cycle < 80 && is_mit(s)) ++commands[static_cast<size_t>(to_motor(s))];
        }
        for (int id = 1; id <= 7; ++id) assert(commands[static_cast<size_t>(id)] == 49);
    }
    std::printf("  one motor goes silent in a run: the others are commanded every cycle: PASS\n");
}

void test_a_bus_that_is_silent_for_a_moment_gets_no_step_when_it_answers_again() {
    // The operator moves joint 1 while the bus answers nothing for 20 cycles (80 ms, a loose
    // plug): after 9 frames the loop sends no more commands, the motors hold their last
    // target, and comm loss is far (50 cycles). Then the answers come. The first command
    // after that must not ask for the 20 cycles of motion at once: it goes on one slew step
    // from the last target a motor got, and so does every command after it.
    const int cut = 30, end = 140;
    const uint64_t quiet_ns = 20ULL * 4000000ULL;
    const auto script = [&](int c) {
        if (c == 20) {
            const double far[6] = {2.0, 0.5, 0.5, 0.0, 0.0, 0.0};   // a long way for joint 1
            running_loop->command_joint_pos(far);
        }
        // The answers to what is sent from now on come 80 ms late. Four cycles later the loop
        // has stopped sending, and what it sends after the gap is answered at once again.
        if (c == cut) board::reply_delay_ns = quiet_ns;
        if (c == cut + 4) board::reply_delay_ns = 0;
    };
    fresh_motors();
    const Outcome o = run(careful_arm(), end, script);
    assert(o.started && !o.comm_loss);
    // The gap is real: cycles without a command to joint 1, and a command a cycle after it.
    int in_gap = 0, after = 0;
    for (const auto& s : board::sent) {
        if (!is_mit(s) || to_motor(s) != 1) continue;
        if (s.cycle >= cut + 4 && s.cycle <= cut + 19) ++in_gap;
        if (s.cycle >= cut + 25 && s.cycle < end) ++after;
    }
    assert(in_gap == 0 && after >= end - (cut + 25) - 1);
    for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, kStep);
    // And it is on its way at the slew rate, not held back: about a hundred steps.
    const std::vector<double> t = targets(1);
    assert(t.back() - t.front() >= 0.6);

    // Without the limit (a DK1) every cycle sends, so there is no gap to come back from.
    fresh_motors();
    RtLoopConfig free_cfg = careful_arm();
    free_cfg.unanswered_frame_limit = 0;
    const Outcome f = run(free_cfg, end, script);
    assert(f.started && !f.comm_loss);
    int all = 0;
    for (const auto& s : board::sent) {
        if (is_mit(s) && to_motor(s) == 1 && s.cycle >= 11 && s.cycle < end) ++all;
    }
    assert(all == end - 11);
    for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, kStep);
    std::printf("  the bus silent for 20 cycles while the arm moves: no step when it answers again: PASS\n");
}

void test_an_adapter_that_takes_nothing_for_a_moment_gets_no_step_when_it_takes_frames_again() {
    // The operator moves joint 1 while the adapter takes no frame for 30 cycles (120 ms, a CAN
    // interface that is down for a moment, comm loss would be at 50). The motors got nothing
    // in that time and hold their last target. The first command that is written again must
    // not ask for the 30 cycles of motion at once: it goes on from the last target a motor
    // was sent, at the slew rate, and the acceleration guard starts from rest.
    const int cut = 30, back = 60, end = 170;
    const double accel = 0.002;   // four cycles to the full slew rate
    const auto script = [&](int c) {
        if (c == 20) {
            const double far[6] = {2.0, 0.5, 0.5, 0.0, 0.0, 0.0};   // a long way for joint 1
            running_loop->command_joint_pos(far);
        }
        // The script runs before the cycle of its number sends: nothing in cut to back - 1.
        if (c == cut) board::refuse_writes.store(true);
        if (c == back) board::refuse_writes.store(false);
    };
    fresh_motors();
    RtLoopConfig cfg = careful_arm();
    cfg.max_accel_per_cycle2 = {accel, accel, accel, accel, accel, accel};
    Outcome o = run(cfg, end, script);
    assert(o.started && !o.comm_loss);
    assert(board::refused >= back - cut);
    for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, kStep);
    assert_goes_on_from_rest(1, cut, back - 1, accel);
    std::vector<double> t = targets(1);
    assert(t.back() - t.front() >= 0.6);   // on its way again, not held back

    // The same for a bus that answers nothing for a moment: the cycles that send no commands.
    const auto quiet = [&](int c) {
        if (c == 20) {
            const double far[6] = {2.0, 0.5, 0.5, 0.0, 0.0, 0.0};
            running_loop->command_joint_pos(far);
        }
        if (c == cut) board::reply_delay_ns = 20ULL * 4000000ULL;
        if (c == cut + 4) board::reply_delay_ns = 0;
    };
    fresh_motors();
    o = run(cfg, end, quiet);
    assert(o.started && !o.comm_loss);
    for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, kStep);
    assert_goes_on_from_rest(1, cut + 4, cut + 19, accel);

    // An adapter that stops in the middle of a cycle: joints 1 to 3 get their commands and
    // move on, joint 4 gets none and goes on from its last one afterwards.
    const auto half = [&](int c) {
        if (c == 20) {
            const double far[6] = {2.0, 0.5, 0.5, 1.0, 0.0, 0.0};
            running_loop->command_joint_pos(far);
        }
        if (c == cut) board::refuse_from_motor.store(4);
        if (c == back) board::refuse_from_motor.store(0);
    };
    fresh_motors();
    o = run(cfg, end, half);
    assert(o.started && !o.comm_loss);
    for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, kStep);
    assert_goes_on_from_rest(4, cut, back - 1, accel);
    int to_joint_1 = 0;
    double at_cut = 0.0, at_back = 0.0;
    for (const auto& c : targets_by_cycle(1)) {
        if (c.first >= cut && c.first < back) ++to_joint_1;
        if (c.first == cut) at_cut = c.second;
        if (c.first == back - 1) at_back = c.second;
    }
    assert(to_joint_1 == back - cut);
    assert(at_back - at_cut >= (back - cut - 2) * kStep);   // joint 1 never waited

    std::printf("  the adapter takes no frame for 30 cycles while the arm moves: on from the last target sent: PASS\n");
}

void test_a_dk1_whose_serial_board_takes_nothing_for_a_moment_gets_no_step_either() {
    // The same for a DK1. Its serial board refuses a write it cannot take in 500
    // microseconds, and the loop then leaves out the rest of that cycle's frames. While that
    // lasts (here 30 cycles, comm loss would be at 50) the target used to run on, and the
    // first frame the board took again asked for all of that way at once: 0.6 rad for a
    // joint at its cap of 0.02 rad a cycle. Now it goes on from the last target sent.
    const int cut = 30, back = 60, end = 170;
    const auto script = [&](int c) {
        if (c == 20) {
            const double far[6] = {2.0, 0.5, 0.5, 0.0, 0.0, 0.0};
            running_loop->command_joint_pos(far);
        }
        if (c == cut) board::refuse_writes.store(true);
        if (c == back) board::refuse_writes.store(false);
    };
    fresh_motors();
    RtLoopConfig cfg = dk1();
    const std::array<double, 6> cap = cfg.max_pos_delta_per_cycle;   // 0.02 and 0.06 rad a cycle
    Outcome o = run(cfg, end, script);
    assert(o.started && !o.comm_loss);
    assert(board::refused >= back - cut);
    for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, cap[static_cast<size_t>(id - 1)]);
    std::vector<std::pair<int, double>> by_cycle = targets_by_cycle(1);
    for (const auto& c : by_cycle) assert(c.first < cut || c.first >= back);   // nothing in the gap
    assert(by_cycle.back().second - by_cycle.front().second >= 1.5);          // and on its way again

    // With its acceleration guard, as a DK1 runs: from rest.
    const double accel = 0.002;
    fresh_motors();
    cfg.max_accel_per_cycle2 = {accel, accel, accel, accel, accel, accel};
    o = run(cfg, end, script);
    assert(o.started && !o.comm_loss);
    for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, cap[static_cast<size_t>(id - 1)]);
    assert_goes_on_from_rest(1, cut, back - 1, accel);

    // The board stops in the middle of a cycle: joints 1 to 3 go on, joint 4 waits.
    const auto half = [&](int c) {
        if (c == 20) {
            const double far[6] = {2.0, 0.5, 0.5, 1.5, 0.0, 0.0};
            running_loop->command_joint_pos(far);
        }
        if (c == cut) board::refuse_from_motor.store(4);
        if (c == back) board::refuse_from_motor.store(0);
    };
    fresh_motors();
    o = run(cfg, end, half);
    assert(o.started && !o.comm_loss);
    for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, cap[static_cast<size_t>(id - 1)]);
    assert_goes_on_from_rest(4, cut, back - 1, accel);
    int to_joint_1 = 0;
    for (const auto& c : targets_by_cycle(1)) {
        if (c.first >= cut && c.first < back) ++to_joint_1;
    }
    assert(to_joint_1 == back - cut);

    // No frame for longer than the 50 cycles: comm loss as before. After the operator's
    // error reset the arm goes on from where it stands, as before.
    const auto long_gap = [&](int c) {
        if (c == 20) {
            const double far[6] = {2.0, 0.5, 0.5, 0.0, 0.0, 0.0};
            running_loop->command_joint_pos(far);
        }
        if (c == cut) board::refuse_writes.store(true);
        if (c == cut + 60) board::refuse_writes.store(false);
        if (c == cut + 70) running_loop->reset_errors(0);
    };
    fresh_motors();
    bool lost = false;
    o = run(cfg, end, [&](int c) {
        long_gap(c);
        if (c == cut + 65) lost = running_loop->get_health().comm_loss;
    });
    assert(o.started && lost && !o.comm_loss);
    by_cycle = targets_by_cycle(1);
    size_t first = 0;
    for (size_t k = 0; k < by_cycle.size(); ++k) {
        assert(by_cycle[k].first < cut || by_cycle[k].first >= cut + 70);
        if (first == 0 && by_cycle[k].first >= cut + 70) first = k;
    }
    assert(first > 0 && first + 8 < by_cycle.size());
    for (size_t k = first + 1; k < by_cycle.size(); ++k) {
        assert(std::fabs(by_cycle[k].second - by_cycle[k - 1].second) <= cap[0] + 2.0 * kCount + 1e-9);
    }
    assert(by_cycle.back().second - by_cycle[first].second >= 1.0);
    std::printf("  a DK1's serial board takes no frame for 30 cycles while the arm moves: no step: PASS\n");
}

// The steps between the frames to one joint from the cycle `from` on: the step to the first
// frame after `from` is counted from the last frame before it.
std::vector<double> steps_from(int id, int from, int count) {
    const std::vector<std::pair<int, double>> t = targets_by_cycle(id);
    std::vector<double> out;
    for (size_t k = 1; k < t.size() && static_cast<int>(out.size()) < count; ++k) {
        if (t[k].first >= from) out.push_back(t[k].second - t[k - 1].second);
    }
    return out;
}

bool sent_in_cycle(int id, int cycle) {
    for (const auto& c : targets_by_cycle(id)) {
        if (c.first == cycle) return true;
    }
    return false;
}

void test_a_frame_or_two_the_adapter_does_not_take_cost_no_new_ramp() {
    // With the acceleration guard on, a joint at its speed cap whose frame the adapter does
    // not take: the motor holds its last target for that cycle. The next frame goes on one
    // step from there at the speed the joint had. It does not start again from rest, which
    // would make an arm whose board refuses a frame now and then jerky and slow. Both arms:
    // a DK1 on its serial board, and an arm that names the careful settings (a YAM).
    const int cut = 36, end = 120;
    const double tol = 2.0 * kCount + 1e-9;
    assert(kMissedCyclesBeforeRest == 5);   // 20 ms at 250 Hz, see control_loop.h
    for (const bool careful : {false, true}) {
        RtLoopConfig cfg = careful ? careful_arm() : dk1();
        const std::array<double, 6> cap = cfg.max_pos_delta_per_cycle;
        // Joint 1 is at its cap 4 cycles after the command, joint 4 of a DK1 (three times
        // the cap) after 12: both before `cut`.
        const double accel = cap[0] / 4.0;
        cfg.max_accel_per_cycle2 = {accel, accel, accel, accel, accel, accel};
        const auto move = [&](int c) {
            if (c == 20) {
                const double far[6] = {2.0, 0.5, 0.5, 1.5, 0.0, 0.0};   // joints 1 and 4 a long way
                running_loop->command_joint_pos(far);
            }
        };

        // One cycle without a frame, and up to the cycle before the limit.
        for (const int missed : {1, 2, kMissedCyclesBeforeRest - 1}) {
            fresh_motors();
            const Outcome o = run(cfg, end, [&](int c) {
                move(c);
                if (c == cut) board::refuse_writes.store(true);
                if (c == cut + missed) board::refuse_writes.store(false);
            });
            assert(o.started && !o.comm_loss && board::refused >= missed);
            for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, cap[static_cast<size_t>(id - 1)]);
            for (const int id : {1, 4}) {
                const double full = cap[static_cast<size_t>(id - 1)];
                for (int c = cut; c < cut + missed; ++c) assert(!sent_in_cycle(id, c));
                assert(sent_in_cycle(id, cut - 1) && sent_in_cycle(id, cut + missed));
                // At the cap before, and at the cap again with the first frame after.
                const std::vector<double> before = steps_from(id, cut - 3, 3);
                const std::vector<double> after = steps_from(id, cut + missed, 6);
                assert(before.size() == 3 && after.size() == 6);
                for (const double d : before) assert(std::fabs(d - full) <= tol);
                for (const double d : after) assert(std::fabs(d - full) <= tol);
            }
        }

        // The same while the joint still speeds up: the guard goes on from the speed of the
        // last frame the motor got. The cycles without a frame do not count as speeding up.
        for (const int missed : {1, kMissedCyclesBeforeRest - 1}) {
            fresh_motors();
            const Outcome o = run(cfg, end, [&](int c) {
                move(c);
                if (c == 21) board::refuse_writes.store(true);
                if (c == 21 + missed) board::refuse_writes.store(false);
            });
            assert(o.started && !o.comm_loss);
            for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, cap[static_cast<size_t>(id - 1)]);
            const std::vector<double> first = steps_from(1, 20, 1);         // the first step of the move
            const std::vector<double> next = steps_from(1, 21 + missed, 1);   // the one after the gap
            assert(first.size() == 1 && next.size() == 1 && !sent_in_cycle(1, 21));
            assert(std::fabs(first[0] - accel) <= tol);
            assert(std::fabs(next[0] - 2.0 * accel) <= tol);
        }

        // A board that does not take a frame now and then: six single cycles, three apart.
        // Every other step is at the cap, and the misses do not add up to a start from rest.
        fresh_motors();
        const Outcome n = run(cfg, end, [&](int c) {
            move(c);
            const bool miss = c >= cut && c < cut + 18 && (c - cut) % 3 == 0;
            board::refuse_writes.store(miss);
        });
        assert(n.started && !n.comm_loss && board::refused >= 6);
        for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, cap[static_cast<size_t>(id - 1)]);
        const std::vector<double> now_and_then = steps_from(1, cut - 3, 3 + 12 + 6);
        assert(now_and_then.size() == 21);
        for (const double d : now_and_then) assert(std::fabs(d - cap[0]) <= tol);

        // The write fails in the middle of one cycle: joints 1 to 3 got their frames, joints
        // 4 to 6 did not. Joint 4 loses that one cycle and is at its speed again with the
        // next frame, so it stays in step with joint 1, which never waited.
        fresh_motors();
        const Outcome h = run(cfg, end, [&](int c) {
            move(c);
            if (c == cut) board::refuse_from_motor.store(4);
            if (c == cut + 1) board::refuse_from_motor.store(0);
        });
        assert(h.started && !h.comm_loss && board::refused >= 1);
        for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, cap[static_cast<size_t>(id - 1)]);
        assert(sent_in_cycle(1, cut) && !sent_in_cycle(4, cut) && sent_in_cycle(4, cut + 1));
        for (const double d : steps_from(1, cut - 3, 10)) assert(std::fabs(d - cap[0]) <= tol);
        const std::vector<double> four = steps_from(4, cut + 1, 6);
        assert(four.size() == 6);
        for (const double d : four) assert(std::fabs(d - cap[3]) <= tol);

        // At the limit the joint has stopped: from rest, as after a longer gap.
        fresh_motors();
        const Outcome l = run(cfg, end, [&](int c) {
            move(c);
            if (c == cut) board::refuse_writes.store(true);
            if (c == cut + kMissedCyclesBeforeRest) board::refuse_writes.store(false);
        });
        assert(l.started && !l.comm_loss);
        for (int id = 1; id <= 6; ++id) assert_no_step(id, 0.1, cap[static_cast<size_t>(id - 1)]);
        assert_goes_on_from_rest(1, cut, cut + kMissedCyclesBeforeRest - 1, accel);
        assert_goes_on_from_rest(4, cut, cut + kMissedCyclesBeforeRest - 1, accel);
    }
    std::printf("  a frame or two the adapter does not take: one cycle lost, no new ramp, from rest after %d: PASS\n",
                kMissedCyclesBeforeRest);
}

void test_a_healthy_run_sends_every_cycle_and_its_stop_switches_off() {
    fresh_motors();
    RtLoopConfig cfg = careful_arm();
    cfg.disable_torque_on_disconnect = true;
    const Outcome o = run(cfg, 60);
    assert(o.started && !o.comm_loss);
    std::array<int, 8> commands = {};
    for (const auto& s : board::sent) {
        if (s.cycle >= 11 && s.cycle < 60 && is_mit(s)) ++commands[static_cast<size_t>(to_motor(s))];
    }
    for (int id = 1; id <= 7; ++id) assert(commands[static_cast<size_t>(id)] == 49);
    for (int id = 1; id <= 7; ++id) assert(count_special(0xFD, id) == 1);
    std::printf("  a healthy run with the limit: a command every cycle, the stop switches off: PASS\n");
}

void test_the_limit_must_leave_room_for_a_cycle() {
    fresh_motors();
    RtLoopConfig cfg = careful_arm();
    cfg.unanswered_frame_limit = 8;
    const Outcome o = run(cfg, 40);
    assert(o.invalid && has(o.refused, "unanswered_frame_limit must be 0 (no limit) or at least 9"));
    assert(board::sent.empty());
    std::printf("  a limit under 9: refused as a wrong config: PASS\n");
}

// --- an adapter that takes no frame at comm loss ----------------------------------

void test_switch_off_frames_the_adapter_refused_are_sent_again() {
    // The adapter takes nothing from cycle 30 on. After 5 such cycles the loop is in comm
    // loss and wants to switch the motors off.
    const auto refuse_until = [](int until) {
        return [until](int c) {
            if (c == 30) board::refuse_writes.store(true);
            if (c == until) board::refuse_writes.store(false);
        };
    };
    RtLoopConfig cfg = careful_arm();
    cfg.max_consecutive_tx_fail_cycles = 5;

    // It takes frames again ten cycles later: the motors are switched off then, once.
    fresh_motors();
    Outcome o = run(cfg, 120, refuse_until(45));
    assert(o.started && o.comm_loss);
    for (int id = 1; id <= 7; ++id) assert(count_special(0xFD, id, true) == 1);
    for (const auto& s : board::sent) {
        if (s.cycle > 30) assert(is_special(s, 0xFD));   // and nothing else after
    }

    // It takes frames again only after the 25 tries: the loop has given up.
    fresh_motors();
    o = run(cfg, 120, refuse_until(90));
    assert(o.started && o.comm_loss);
    assert(count_special(0xFD, 0, true) == 0);
    assert(board::refused >= 5 + 26);

    // Without tries (a DK1): one try, as before.
    fresh_motors();
    cfg.comm_loss_disable_retries = 0;
    o = run(cfg, 120, refuse_until(45));
    assert(o.started && o.comm_loss);
    assert(count_special(0xFD, 0, true) == 0);
    std::printf("  switch-off frames the adapter refused: sent again for 25 cycles, once without: PASS\n");
}

// --- what is refused as a whole ----------------------------------------------------

void test_a_gravity_model_that_does_not_load() {
    fresh_motors();
    RtLoopConfig cfg = careful_arm();
    cfg.model_path = "/nonexistent/arm.xml";
    cfg.require_gravity_model = true;
    Outcome o = run(cfg, 40);
    assert(!o.started && !o.invalid);
    assert(has(o.refused, "the arm's gravity model could not be loaded (/nonexistent/arm.xml)"));
    assert(has(o.refused, "No motor was switched on"));
    assert(board::sent.empty());

    // No model named is no model either.
    fresh_motors();
    cfg.model_path.clear();
    o = run(cfg, 40);
    assert(!o.started && !o.invalid);
    assert(has(o.refused, "the arm's gravity model could not be loaded (no model is named)"));
    assert(board::sent.empty());

    // An arm that does not ask for it (a DK1) warns and runs, as before, with a model that
    // does not load and with none.
    for (const char* path : {"/nonexistent/arm.xml", ""}) {
        fresh_motors();
        cfg.model_path = path;
        cfg.require_gravity_model = false;
        o = run(cfg, 40);
        assert(o.started);
    }
    std::printf("  a gravity model that does not load: refused where the arm needs it: PASS\n");
}

void test_the_gripper_homing_is_only_for_an_arm_like_the_dk1() {
    // The homing stores a new zero in the gripper motor and takes seconds.
    fresh_motors();
    RtLoopConfig cfg = careful_arm();
    cfg.gripper_home_at_start = true;              // with motors that have a CAN timeout
    Outcome o = run(cfg, 40);
    assert(o.invalid && has(o.refused, "gripper_home_at_start is only for an arm on a serial board"));
    assert(board::sent.empty());

    cfg.max_start_gap_ms = 0;
    cfg.transport = "socketcan";                   // on a CAN interface (never opened here)
    cfg.serial_port = "no_such_interface";
    o = run(cfg, 40);
    assert(o.invalid && has(o.refused, "gripper_home_at_start is only for an arm on a serial board"));
    assert(board::sent.empty());

    // A DK1 homes as always: the new zero is stored once.
    fresh_motors();
    o = run(dk1(), 40);
    assert(o.started);
    assert(count_special(0xFE, 7) == 1);
    std::printf("  the gripper homing: refused with a CAN timeout or on a CAN interface: PASS\n");
}

}  // namespace

int main() {
    vclock::main_thread = pthread_self();
    std::printf("test_arm_start_safety\n");
    test_a_joint_is_read_in_the_turn_its_range_is_in();
    test_a_joint_outside_its_range_is_refused_before_anything_is_driven();
    test_a_joint_inside_the_slack_goes_to_its_limit_without_a_step();
    test_a_dk1_is_not_checked_and_its_clamp_makes_no_step_either();
    test_a_silent_bus_gets_one_frame_at_a_start();
    test_one_silent_motor_never_fills_the_limit_and_the_others_are_switched_off();
    test_a_bus_that_goes_silent_gets_nine_more_frames_and_no_switch_off();
    test_one_motor_that_goes_silent_does_not_stop_the_commands();
    test_a_bus_that_is_silent_for_a_moment_gets_no_step_when_it_answers_again();
    test_an_adapter_that_takes_nothing_for_a_moment_gets_no_step_when_it_takes_frames_again();
    test_a_dk1_whose_serial_board_takes_nothing_for_a_moment_gets_no_step_either();
    test_a_frame_or_two_the_adapter_does_not_take_cost_no_new_ramp();
    test_a_healthy_run_sends_every_cycle_and_its_stop_switches_off();
    test_the_limit_must_leave_room_for_a_cycle();
    test_switch_off_frames_the_adapter_refused_are_sent_again();
    test_a_gravity_model_that_does_not_load();
    test_the_gripper_homing_is_only_for_an_arm_like_the_dk1();
    std::printf("test_arm_start_safety: all PASS\n");
    return 0;
}

#endif  // __linux__
