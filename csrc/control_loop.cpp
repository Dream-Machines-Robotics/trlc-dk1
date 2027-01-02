#include "control_loop.h"
#include "rt_utils.h"
#include "slew.h"
#include "strong_grip.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <chrono>
#include <sstream>
#include <stdexcept>
#include <time.h>

namespace trlc {

static uint64_t now_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

static void sleep_until_ns(uint64_t target_ns) {
#ifdef __APPLE__
    // macOS lacks clock_nanosleep: sleep what is left until the target. (The mach
    // clock is not the clock of now_ns(): it stands still while the machine sleeps,
    // so a target converted to it lay hours ahead on a Mac that had ever slept and
    // the loop never woke.)
    const uint64_t now = now_ns();
    if (target_ns > now) {
        const uint64_t left = target_ns - now;
        struct timespec ts = {static_cast<time_t>(left / 1000000000ULL),
                              static_cast<long>(left % 1000000000ULL)};
        nanosleep(&ts, nullptr);
    }
#else
    struct timespec ts;
    ts.tv_sec = static_cast<time_t>(target_ns / 1000000000ULL);
    ts.tv_nsec = static_cast<long>(target_ns % 1000000000ULL);
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
#endif
}

static void sleep_ms(int ms) {
    struct timespec ts = {ms / 1000, (ms % 1000) * 1000000};
    nanosleep(&ts, nullptr);
}

// The whole turns to take off a motor's reading so that it lies within half a turn of
// mid: the middle of the joint's range, so a joint whose range reaches past pi (or that
// stands one count above pi) is read in the turn its range is in.
static double whole_turns(double pos, double mid) {
    constexpr double kTwoPi = 6.283185307179586;
    return std::round((pos - mid) / kTwoPi) * kTwoPi;
}

// The frames of one cycle: a command to each of the seven motors. A cycle that also writes
// the gripper's control mode sends one more.
constexpr int kCycleFrames = 7;

RtControlLoop::RtControlLoop(const RtLoopConfig& cfg) : RtControlLoop(cfg, nullptr) {}

RtControlLoop::RtControlLoop(const RtLoopConfig& cfg, std::unique_ptr<MotorBus> bus)
    : cfg_(cfg), bus_(std::move(bus)) {
    disable_torque_on_disconnect_.store(cfg_.disable_torque_on_disconnect,
                                        std::memory_order_relaxed);
    if (!cfg_.label.empty()) arm_prefix_ = "[" + cfg_.label + "] ";
}

const char* RtControlLoop::cycle_tag(uint64_t loop_count) {
    if (cfg_.label.empty()) {
        std::snprintf(tag_buf_, sizeof(tag_buf_), "[cycle %llu]",
                      static_cast<unsigned long long>(loop_count));
    } else {
        std::snprintf(tag_buf_, sizeof(tag_buf_), "[%s cycle %llu]", cfg_.label.c_str(),
                      static_cast<unsigned long long>(loop_count));
    }
    return tag_buf_;
}

// Write a frame then wait for and read the response.
size_t RtControlLoop::exchange(const uint8_t* tx, uint8_t* rx_buf, size_t rx_max, int timeout_us,
                               bool switch_off) {
    const int limit = cfg_.unanswered_frame_limit;
    // Nothing answers on this bus: not one more frame into its adapter. The last frame of
    // the limit is kept for switching the motors off after a failed start: when only one
    // motor is silent, the first of the others answers it and the rest follow.
    if (limit > 0 && unanswered_ >= (switch_off ? limit : limit - 1)) return 0;
    bus_->write(tx, 30, SerialPort::kDefaultWriteTimeoutUs);
    const size_t n = bus_->read_with_timeout(rx_buf, rx_max, timeout_us);
    if (limit > 0) unanswered_ = n > 0 ? 0 : unanswered_ + 1;
    return n;
}

bool RtControlLoop::send_frame(const uint8_t* frame, bool& cycle_tx_failed) {
    ++health_rt_.total_tx_frames;
    if (cycle_tx_failed) {
        // The adapter already refused a frame this cycle: don't spend the rest of
        // the cycle's budget waiting on it again.
        ++health_rt_.total_write_errors;
        return false;
    }
    if (!bus_->write(frame, 30, cfg_.tx_frame_timeout_us)) {
        ++health_rt_.total_write_errors;
        cycle_tx_failed = true;
        return false;
    }
    if (cfg_.unanswered_frame_limit > 0) {
        // Which motor it went to, so that its answer tells how many frames are younger.
        ++unanswered_;
        const CanFrame f = frame_to_can(frame);
        const uint32_t to = f.id == 0x7FF ? f.data[0] : (f.id & 0xFF);
        for (size_t i = 0; i < 7 && i < cfg_.motors.size(); ++i) {
            if (cfg_.motors[i].slave_id == to) {
                frames_since_[i] = 0;
            } else if (frames_since_[i] < 1000000) {
                ++frames_since_[i];
            }
        }
    }
    return true;
}

RtControlLoop::~RtControlLoop() {
    stop();
}

void RtControlLoop::start() {
    if (running_.load()) {
        throw std::runtime_error("RtControlLoop already running");
    }

    // Validate configuration
    if (cfg_.loop_hz <= 0.0 || cfg_.loop_hz > 10000.0) {
        throw std::invalid_argument("loop_hz must be in (0, 10000], got: " +
                                    std::to_string(cfg_.loop_hz));
    }
    if (cfg_.motors.size() < 7) {
        throw std::invalid_argument("Need at least 7 motor descriptors (6 arm + 1 gripper), got: " +
                                    std::to_string(cfg_.motors.size()));
    }
    if (cfg_.command_timeout_s <= 0.0) {
        throw std::invalid_argument("command_timeout_s must be positive, got: " +
                                    std::to_string(cfg_.command_timeout_s));
    }
    if (cfg_.strong_gripper_torque_nm < 0.0 || cfg_.strong_gripper_torque_nm > kStrongGripMaxNm) {
        throw std::invalid_argument("strong_gripper_torque_nm must be in [0, " +
                                    std::to_string(kStrongGripMaxNm) + "] Nm, got: " +
                                    std::to_string(cfg_.strong_gripper_torque_nm));
    }
    if (cfg_.min_motors_required < 0 || cfg_.min_motors_required > 6) {
        throw std::invalid_argument("min_motors_required must be in [0, 6], got: " +
                                    std::to_string(cfg_.min_motors_required));
    }

    if (cfg_.gripper_mode_on_stop != 0 && cfg_.gripper_mode_on_stop != 1) {
        throw std::invalid_argument("gripper_mode_on_stop must be 0 (leave) or 1 (MIT), got: " +
                                    std::to_string(cfg_.gripper_mode_on_stop));
    }
    if (cfg_.open_settle_ms < 0) {
        throw std::invalid_argument("open_settle_ms must not be negative, got: " +
                                    std::to_string(cfg_.open_settle_ms));
    }
    const bool serial = cfg_.transport.empty() || cfg_.transport == "serial";
    if (cfg_.gripper_home_at_start && (!serial || cfg_.max_start_gap_ms > 0)) {
        // The homing stores a new zero in the gripper motor and takes seconds.
        throw std::invalid_argument(
            "gripper_home_at_start is only for an arm on a serial board whose motors have no "
            "CAN timeout (max_start_gap_ms 0): it stores a new zero in the gripper motor. "
            "Got transport " + cfg_.transport + ", max_start_gap_ms " +
            std::to_string(cfg_.max_start_gap_ms));
    }
    if (cfg_.unanswered_frame_limit != 0 && cfg_.unanswered_frame_limit < kCycleFrames + 2) {
        throw std::invalid_argument("unanswered_frame_limit must be 0 (no limit) or at least " +
                                    std::to_string(kCycleFrames + 2) + ", got: " +
                                    std::to_string(cfg_.unanswered_frame_limit));
    }
    if (cfg_.comm_loss_disable_retries < 0) {
        throw std::invalid_argument("comm_loss_disable_retries must not be negative, got: " +
                                    std::to_string(cfg_.comm_loss_disable_retries));
    }
    if (!bus_) bus_ = make_motor_bus(cfg_.transport);
    reply_by_slave_id_ = serial;
    {
        std::vector<uint16_t> reply_ids;
        for (const auto& m : cfg_.motors) reply_ids.push_back(m.master_id);
        bus_->expect_replies_from(reply_ids.data(), reply_ids.size());
    }

    if (cfg_.telemetry) {
        if (cfg_.telemetry_ring_size < 64 || cfg_.telemetry_ring_size > 65536) {
            throw std::invalid_argument("telemetry_ring_size must be in [64, 65536], got: " +
                                        std::to_string(cfg_.telemetry_ring_size));
        }
        telem_ = std::make_unique<TelemetryRing>(static_cast<size_t>(cfg_.telemetry_ring_size));
    } else {
        telem_.reset();
    }

    gripper_obs_max_ = cfg_.strong_gripper_torque_nm > 0.0
        ? std::numeric_limits<double>::infinity() : 1.0;
    gripper_cmd_max_ = strong_grip_cmd_max(cfg_.strong_gripper_torque_nm > 0.0);

    if (!bus_->open(cfg_.serial_port)) {
        if (cfg_.transport == "socketcan") {
            const std::string why = bus_->last_error();
            throw std::runtime_error("Failed to open CAN interface " + cfg_.serial_port +
                                     (why.empty() ? "" : " (" + why + ")"));
        }
        throw std::runtime_error("Failed to open serial port: " + cfg_.serial_port);
    }

    pos_offset_ = {};
    unanswered_ = 0;
    frames_since_ = {};
    bus_silent_ = false;
    gripper_mode_acked_.store(-1, std::memory_order_release);
    gripper_mode_written_.store(0, std::memory_order_release);
    gripper_closed_pos_.store(cfg_.gripper_closed_pos, std::memory_order_release);

    // Everything that can take long comes before the first motor is switched on: from
    // then on a motor with a CAN timeout waits for its first command (max_start_gap_ms).
    if (cfg_.model_path.empty()) {
        if (cfg_.require_gravity_model) {
            // No model named is no model either.
            bus_->close_bounded(500);
            throw std::runtime_error(
                "Motor initialization failed: the arm's gravity model could not be loaded (no model "
                "is named). No motor was switched on.");
        }
    } else if (!grav_comp_.load(cfg_.model_path, 6)) {
        if (cfg_.require_gravity_model) {
            // Without its gravity torques this arm sags under its own weight.
            bus_->close_bounded(500);
            throw std::runtime_error(
                "Motor initialization failed: the arm's gravity model could not be loaded (" +
                cfg_.model_path + "). No motor was switched on.");
        }
        std::fprintf(stderr, "%sWarning: gravity compensation disabled (failed to load model)\n", arm_prefix_.c_str());
    }
    if (cfg_.rt_use_mlockall) lock_memory_early();
    first_on_ns_ = 0;
    loop_ready_ns_.store(0, std::memory_order_release);

    sleep_ms(cfg_.open_settle_ms);
    configure_motors();

    if (cfg_.gripper_home_at_start) {
        calibrate_gripper();
        gripper_mode_written_.store(4, std::memory_order_release);
        gripper_drive_.store(static_cast<int>(GripperDrive::POSITION), std::memory_order_release);
    } else {
        // Nothing is written to the gripper motor and it does not move: it rests until
        // the caller has found its stops (set_gripper_range) and asks for POSITION.
        read_gripper_start_state();
        gripper_open_pos_.store(cfg_.gripper_open_pos, std::memory_order_release);
        gripper_drive_.store(static_cast<int>(GripperDrive::REST), std::memory_order_release);
    }

    // Initialize command buffer to current position
    {
        uint64_t s = cmd_seq_.load(std::memory_order_relaxed);
        cmd_seq_.store(s + 1, std::memory_order_release);
        for (int i = 0; i < 6; ++i) {
            cmd_buf_.q_des[static_cast<size_t>(i)] = state_buf_.pos[static_cast<size_t>(i)];
        }
        cmd_buf_.gripper_des = 0.0;
        cmd_buf_.timestamp_ns = now_ns();
        cmd_seq_.store(s + 2, std::memory_order_release);
    }

    std::fprintf(stderr, "%sCommand buffer initialized to current pos:\n", arm_prefix_.c_str());
    for (int i = 0; i < 6; ++i) {
        std::fprintf(stderr, "%s  joint[%d] q_des=%.4f (from state_buf_.pos=%.4f)\n", arm_prefix_.c_str(),
                     i, cmd_buf_.q_des[static_cast<size_t>(i)],
                     state_buf_.pos[static_cast<size_t>(i)]);
    }

    const bool timed = cfg_.max_start_gap_ms > 0 && first_on_ns_ != 0;
    if (timed) {
        const double gap_ms = static_cast<double>(now_ns() - first_on_ns_) / 1e6;
        if (gap_ms > cfg_.max_start_gap_ms) refuse_late_start(gap_ms, true);
    }

    thread_exited_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    thread_ = std::thread(&RtControlLoop::rt_thread_func, this);

    if (timed) {
        // The thread's way to its first commands counts too (its warm-up cycles only read
        // the motors). It is short, so wait for it.
        const uint64_t deadline = now_ns() + 1000000000ULL;
        while (loop_ready_ns_.load(std::memory_order_acquire) == 0 && now_ns() < deadline) sleep_ms(1);
        const double gap_ms = start_gap_ms();
        if (gap_ms < 0) {   // the thread never got to its commands
            stop();
            refuse_late_start(1000.0 + static_cast<double>(cfg_.max_start_gap_ms), false);
        }
        if (gap_ms > cfg_.max_start_gap_ms) {
            // The thread saw it too and ended without a command.
            const uint64_t until = now_ns() + 500000000ULL;
            while (!thread_exited_.load(std::memory_order_acquire) && now_ns() < until) sleep_ms(1);
            if (!thread_exited_.load(std::memory_order_acquire)) {
                stop();
                refuse_late_start(gap_ms, false);
            }
            running_.store(false, std::memory_order_release);
            thread_.join();
            refuse_late_start(gap_ms, true);
        }
        std::fprintf(stderr, "%sFirst command %.0f ms after the first motor was switched on (limit %d ms)\n",
                     arm_prefix_.c_str(), gap_ms, cfg_.max_start_gap_ms);
    }
}

// The motors may have switched themselves off already: nothing is driven, the caller starts
// again. Motors are left as after any failed start (bus_open: stop() has not run yet).
void RtControlLoop::refuse_late_start(double gap_ms, bool bus_open) {
    if (bus_open && !cfg_.keep_on_after_failed_start) {
        uint8_t frame[30];
        uint8_t rx_buf[256];
        for (const auto& m : cfg_.motors) {
            build_disable_frame(frame, m.slave_id);
            exchange(frame, rx_buf, sizeof(rx_buf), 50000, true);
        }
    }
    char text[256];
    std::snprintf(text, sizeof(text),
                  "Motor initialization failed: the start took %.0f ms from switching the motors on, "
                  "longer than the %d ms they wait for a first command. Nothing was driven. Start again.",
                  gap_ms, cfg_.max_start_gap_ms);
    throw std::runtime_error(text);
}

bool RtControlLoop::stop(int timeout_ms) {
    if (!running_.load()) return !thread_abandoned_;
    running_.store(false, std::memory_order_release);

    // Bounded join: the thread leaves its loop within one cycle (every write in
    // it is deadline-bound), but teardown must never hang on an unforeseen block
    // - a hung stop() once kept a deploy's process alive until SIGKILL
    // (bumblebee 2026-09-30).
    const uint64_t deadline = now_ns() + static_cast<uint64_t>(std::max(timeout_ms, 0)) * 1000000ULL;
    while (!thread_exited_.load(std::memory_order_acquire) && now_ns() < deadline) {
        sleep_ms(1);
    }
    if (!thread_exited_.load(std::memory_order_acquire)) {
        std::fprintf(stderr,
                     "%sRtControlLoop: RT thread did not exit within %d ms - abandoning it "
                     "(port left open, motors keep their last command). The arm's bus is "
                     "wedged: check its CAN cable/connectors and motor power.\n",
                     arm_prefix_.c_str(), timeout_ms);
        thread_abandoned_ = true;
        if (thread_.joinable()) thread_.detach();
        return false;
    }
    if (thread_.joinable()) thread_.join();

    uint8_t frame[30];
    uint8_t rx_buf[256];

    // With a frame limit: the answers to the loop's last frames may still be on their way.
    // What comes in the next moment tells that the motors are still there.
    const int limit = cfg_.unanswered_frame_limit;
    if (limit > 0 && !bus_silent_ && bus_->read_with_timeout(rx_buf, sizeof(rx_buf), 5000) > 0) {
        unanswered_ = 0;
    }
    // Drain any pending data from the serial buffer
    while (bus_->read_all(rx_buf, sizeof(rx_buf)) > 0) {}

    // A gripper motor this loop switched to another control mode goes back to the
    // one it is expected in (cfg_.gripper_mode_on_stop), switched off first: what
    // drives the arm next finds the motor as this loop found it. Written to the
    // motor's memory only.
    // The loop heard nothing at its end: more frames would only jam the adapter.
    bool silent = limit > 0 && bus_silent_;
    if (silent) {
        std::fprintf(stderr, "%sThe motors did not answer at the end: nothing more is sent to them\n",
                     arm_prefix_.c_str());
    }
    const int mode_now = gripper_mode_written_.load(std::memory_order_acquire);
    if (!silent && cfg_.gripper_mode_on_stop > 0 && mode_now != 0 &&
        mode_now != cfg_.gripper_mode_on_stop && cfg_.motors.size() >= 7) {
        const auto& gm = cfg_.motors[6];
        const uint8_t mode = static_cast<uint8_t>(cfg_.gripper_mode_on_stop);
        build_disable_frame(frame, gm.slave_id);
        bool back = (limit <= 0 || unanswered_ < limit - 1) && bus_->write(frame, 30, 5000);
        if (back && limit > 0) ++unanswered_;
        back = back && write_gripper_mode(mode);
        std::fprintf(stderr, "%sGripper motor switched off, control mode %d %s\n", arm_prefix_.c_str(),
                     static_cast<int>(mode),
                     back ? "restored" : "NOT confirmed - the motor did not acknowledge it");
    }

    // Disable all motors — send all frames back-to-back without waiting
    // for individual responses.  The motors will process the disable
    // commands regardless of whether we read the acks.
    // Runtime flag (set_disable_torque_on_disconnect), seeded from the config:
    // the session layer turns it on only once the arm is parked at its rest
    // pose, so an abort mid-session leaves the motors energised and holding.
    const bool release = disable_torque_on_disconnect_.load(std::memory_order_relaxed);
    bool released = false;
    if (release && !silent) {
        // Short per-frame deadline: through a wedged adapter the frames cannot
        // arrive anyway, and waiting would only delay the teardown.
        released = true;
        for (const auto& m : cfg_.motors) {
            build_disable_frame(frame, m.slave_id);
            if (limit > 0 && unanswered_ >= limit) {
                // Nothing answered the frames before: no more into this adapter.
                silent = true;
                released = false;
                break;
            }
            if (!bus_->write(frame, 30, 5000)) {
                released = false;
                break;
            }
            // With a limit each frame's answer is read, so a motor that answers makes room.
            if (limit > 0) {
                unanswered_ = bus_->read_with_timeout(rx_buf, sizeof(rx_buf), 2000) > 0 ? 0 : unanswered_ + 1;
            }
        }
        // Brief pause for the last frame to be transmitted over USB
        if (released) sleep_ms(20);
    }

    const bool closed = bus_->close_bounded(500);
    std::fprintf(stderr, "%sRtControlLoop stopped (motors %s)%s\n", arm_prefix_.c_str(),
                 released ? "released"
                          : release ? (silent ? "NOT released - they did not answer"
                                              : "NOT released - the port refused the disable frames")
                          // Motors with a CAN timeout do not hold: they switch themselves off.
                          : cfg_.max_start_gap_ms > 0 ? "left on, they switch themselves off "
                                                        "once no command comes"
                                    : "left energised, holding position",
                 closed ? "" : " - serial port close timed out (adapter not draining)");
    return true;
}

void RtControlLoop::command_joint_pos(const double* q6) {
    uint64_t s = cmd_seq_.load(std::memory_order_relaxed);
    cmd_seq_.store(s + 1, std::memory_order_release);
    std::memcpy(cmd_buf_.q_des.data(), q6, 6 * sizeof(double));
    cmd_buf_.timestamp_ns = now_ns();
    cmd_seq_.store(s + 2, std::memory_order_release);
}

void RtControlLoop::command_gripper(double normalized) {
    normalized = std::clamp(normalized, 0.0, gripper_cmd_max_);
    uint64_t s = cmd_seq_.load(std::memory_order_relaxed);
    cmd_seq_.store(s + 1, std::memory_order_release);
    cmd_buf_.gripper_des = normalized;
    cmd_buf_.timestamp_ns = now_ns();
    cmd_seq_.store(s + 2, std::memory_order_release);
}

size_t RtControlLoop::read_telemetry(uint64_t from, TelemetrySlot* out, size_t max,
                                     uint64_t& next, uint64_t& dropped) const {
    if (!telem_) {
        next = from;
        dropped = 0;
        return 0;
    }
    return telem_->read(from, out, max, next, dropped);
}

JointState RtControlLoop::get_joint_state() const {
    JointState result;
    for (int attempt = 0; attempt < 100; ++attempt) {
        uint64_t s1 = state_seq_.load(std::memory_order_acquire);
        if (s1 & 1) continue;
        for (int i = 0; i < 6; ++i) {
            result.pos[static_cast<size_t>(i)] = state_buf_.pos[static_cast<size_t>(i)];
            result.vel[static_cast<size_t>(i)] = state_buf_.vel[static_cast<size_t>(i)];
            result.torque[static_cast<size_t>(i)] = state_buf_.torque[static_cast<size_t>(i)];
        }
        uint64_t s2 = state_seq_.load(std::memory_order_acquire);
        if (s1 == s2) return result;
    }
    return result;
}

GripperState RtControlLoop::get_gripper_state() const {
    GripperState result;
    for (int attempt = 0; attempt < 100; ++attempt) {
        uint64_t s1 = state_seq_.load(std::memory_order_acquire);
        if (s1 & 1) continue;
        result.pos = state_buf_.pos[6];
        result.torque = state_buf_.torque[6];
        result.vel = state_buf_.vel[6];
        uint64_t s2 = state_seq_.load(std::memory_order_acquire);
        if (s1 == s2) {
            const double open_pos = gripper_open_pos_.load(std::memory_order_acquire);
            double range = gripper_closed_pos_.load(std::memory_order_acquire) - open_pos;
            if (std::abs(range) > 1e-6) {
                result.pos = std::clamp((result.pos - open_pos) / range, 0.0, gripper_obs_max_);
            }
            return result;
        }
    }
    return result;
}

GripperState RtControlLoop::get_gripper_motor_state() const {
    GripperState result;
    for (int attempt = 0; attempt < 100; ++attempt) {
        uint64_t s1 = state_seq_.load(std::memory_order_acquire);
        if (s1 & 1) continue;
        result.pos = state_buf_.pos[6];
        result.torque = state_buf_.torque[6];
        result.vel = state_buf_.vel[6];
        if (state_seq_.load(std::memory_order_acquire) == s1) return result;
    }
    return result;
}

void RtControlLoop::set_gripper_range(double open_pos, double closed_pos) {
    gripper_open_pos_.store(open_pos, std::memory_order_release);
    gripper_closed_pos_.store(closed_pos, std::memory_order_release);
}

void RtControlLoop::set_gripper_drive(GripperDrive drive) {
    gripper_drive_.store(static_cast<int>(drive), std::memory_order_release);
}

void RtControlLoop::command_gripper_mit(double kp, double kd, double q, double dq, double tau) {
    uint64_t s = gmit_seq_.load(std::memory_order_relaxed);
    gmit_seq_.store(s + 1, std::memory_order_release);
    gmit_buf_.kp = kp;
    gmit_buf_.kd = kd;
    gmit_buf_.q = q;
    gmit_buf_.dq = dq;
    gmit_buf_.tau = tau;
    gmit_buf_.timestamp_ns = now_ns();
    gmit_seq_.store(s + 2, std::memory_order_release);
}

bool RtControlLoop::get_state_at(uint64_t ts_ns, TimedJointSnapshot& out) const {
    // Lock-free, single-producer / multi-consumer ring read.
    //
    // The RT thread (producer) writes a slot and then release-stores the new
    // write_idx. Readers acquire-load write_idx, scan slots from newest to
    // oldest looking for one with ts_mono_ns <= ts_ns, copy out, then re-load
    // write_idx to verify the slot they read wasn't overwritten between the
    // first load and the copy. If the slot was lapped (new_idx - found_idx
    // > STATE_RING_SIZE), retry up to a few times.
    constexpr int MAX_ATTEMPTS = 4;
    for (int attempt = 0; attempt < MAX_ATTEMPTS; ++attempt) {
        const uint64_t idx = state_ring_write_idx_.load(std::memory_order_acquire);
        if (idx == 0) return false;
        const size_t scan = std::min<size_t>(STATE_RING_SIZE, idx);
        size_t found_slot = 0;
        uint64_t found_slot_idx = 0;
        bool found = false;
        for (size_t i = 0; i < scan; ++i) {
            const uint64_t slot_idx = idx - 1 - i;
            const RingSlot& s = state_ring_[slot_idx % STATE_RING_SIZE];
            if (s.ts_mono_ns <= ts_ns) {
                out.ts_mono_ns = s.ts_mono_ns;
                for (int j = 0; j < 6; ++j) {
                    out.joints.pos[static_cast<size_t>(j)] = s.pos[static_cast<size_t>(j)];
                    out.joints.vel[static_cast<size_t>(j)] = s.vel[static_cast<size_t>(j)];
                    out.joints.torque[static_cast<size_t>(j)] = s.torque[static_cast<size_t>(j)];
                }
                // Gripper: normalize to [0, 1] like get_gripper_state() does,
                // for consistency with the legacy "latest" API (upper bound
                // gripper_obs_max_: open-ended with strong grip on).
                double gpos = s.pos[6];
                const double open_pos = gripper_open_pos_.load(std::memory_order_acquire);
                const double range = gripper_closed_pos_.load(std::memory_order_acquire) - open_pos;
                if (std::abs(range) > 1e-6) {
                    gpos = std::clamp((gpos - open_pos) / range, 0.0, gripper_obs_max_);
                }
                out.gripper.pos = gpos;
                out.gripper.torque = s.torque[6];
                out.gripper.vel = s.vel[6];
                found_slot = slot_idx % STATE_RING_SIZE;
                (void)found_slot;
                found_slot_idx = slot_idx;
                found = true;
                break;
            }
        }
        if (!found) return false;

        // Verify the slot we copied wasn't overwritten while we were reading it.
        const uint64_t new_idx = state_ring_write_idx_.load(std::memory_order_acquire);
        if (new_idx - found_slot_idx <= STATE_RING_SIZE) {
            return true;  // slot still in-ring
        }
        // Otherwise the producer lapped us. Retry.
    }
    return false;  // gave up after MAX_ATTEMPTS races
}

HealthState RtControlLoop::get_health() const {
    HealthState result;
    for (int attempt = 0; attempt < 100; ++attempt) {
        uint64_t s1 = health_seq_.load(std::memory_order_acquire);
        if (s1 & 1) continue;
        result = health_buf_;
        uint64_t s2 = health_seq_.load(std::memory_order_acquire);
        if (s1 == s2) return result;
    }
    return result;  // best effort
}

void RtControlLoop::reset_errors(int timeout_ms) {
    if (!running_.load(std::memory_order_acquire)) return;
    uint64_t before = error_reset_ack_.load(std::memory_order_acquire);
    error_reset_requested_.store(true, std::memory_order_release);
    if (timeout_ms <= 0) return;  // fire-and-forget
    for (int waited = 0; waited < timeout_ms; ++waited) {
        if (error_reset_ack_.load(std::memory_order_acquire) != before) return;
        if (!running_.load(std::memory_order_acquire)) return;
        struct timespec ts = {0, 1000000};  // 1ms
        nanosleep(&ts, nullptr);
    }
    throw std::runtime_error("reset_errors() timed out waiting for RT thread acknowledgment");
}

PerfSnapshot RtControlLoop::get_perf() const { return perf_.snapshot(); }

size_t RtControlLoop::read_cycle_times(float* buf, size_t max) const {
    return perf_.read_ring(buf, max);
}

void RtControlLoop::reset_perf(int timeout_ms) { perf_.reset(timeout_ms); }

// --- Motor configuration ---

void RtControlLoop::configure_motors() {
    if (cfg_.motors.size() < 7) {
        throw std::runtime_error("Need at least 7 motor descriptors (6 arm + 1 gripper)");
    }

    uint8_t frame[30];
    uint8_t rx_buf[256];

    // With a frame limit one frame goes out first and gets time to be answered, as in the
    // arm check (motor_registers.py): on a bus where nothing answers, every frame stays in
    // the adapter.
    bool first_frame = cfg_.unanswered_frame_limit > 0;
    for (const auto& m : cfg_.motors) {
        for (int attempt = 0; attempt < 3; ++attempt) {
            build_refresh_frame(frame, m.slave_id);
            const size_t n = exchange(frame, rx_buf, sizeof(rx_buf), first_frame ? 100000 : 10000);
            if (first_frame && n == 0) {
                // No power on the arm or no cable: the start ends here, before any motor is
                // switched on.
                throw std::runtime_error(
                    "Motor initialization failed: " + m.name + " did not answer the first frame on " +
                    cfg_.serial_port + ", so nothing more was sent. No motor was switched on. Check "
                    "that the arm has power, that its emergency stop is released and that its CAN "
                    "cable is connected.");
            }
            first_frame = false;
        }
        std::fprintf(stderr, "%s%s (slave=%d master=0x%02X) connected\n", arm_prefix_.c_str(),
                     m.name.c_str(), m.slave_id, m.master_id);
    }

    // Switch arm joints to MIT mode and enable
    // clear_fault: only for a motor whose answer showed that it is not on. A motor that
    // is on, and may be holding the arm, is never sent more than the switch-on.
    auto switch_on = [&](const MotorDescriptor& m, bool clear_fault = false) {
        if (clear_fault) {
            build_clear_error_frame(frame, m.slave_id);
            exchange(frame, rx_buf, sizeof(rx_buf), 10000);
        }
        if (cfg_.write_joint_mode_on_start) {
            build_switch_mode_frame(frame, m.slave_id, 1);
            exchange(frame, rx_buf, sizeof(rx_buf), 100000);
        }
        build_enable_frame(frame, m.slave_id);
        if (cfg_.max_start_gap_ms > 0 && first_on_ns_ == 0) first_on_ns_ = now_ns();
        exchange(frame, rx_buf, sizeof(rx_buf), 100000);
    };
    for (size_t i = 0; i < 6; ++i) switch_on(cfg_.motors[i]);

    // Drain any leftover bytes from mode-switch / enable responses
    parser_.clear();
    sleep_ms(50);
    while (true) {
        size_t n = bus_->read_all(rx_buf, sizeof(rx_buf));
        if (n == 0) break;
    }

    // Read initial arm state — retry multiple times to ensure we get all 6 motors
    std::array<bool, 6> got_initial = {};
    std::array<int, 6> param_resp_count = {};  // track motors stuck returning param responses
    // With clear_errors_on_start: the state code of a joint that answered but is not on
    // (0 = on or not seen). It is switched on again before the next round.
    std::array<uint8_t, 6> not_on_code = {};
    std::array<bool, 6> switch_on_again = {};
    int total_got = 0;

    for (int round = 0; round < 8 && total_got < 6; ++round) {
        std::vector<std::array<uint8_t, RX_PACKET_LEN>> packets;
        for (size_t i = 0; i < 6; ++i) {
            if (got_initial[i]) continue;
            const auto& m = cfg_.motors[i];

            // If a motor keeps returning param responses, re-cycle it
            if (round > 0 && param_resp_count[i] >= 2) {
                std::fprintf(stderr, "%s  [init round %d] motor %zu (%s) stuck in param mode — "
                             "disable/re-enable\n", arm_prefix_.c_str(), round, i, m.name.c_str());
                build_disable_frame(frame, m.slave_id);
                exchange(frame, rx_buf, sizeof(rx_buf), 50000);
                sleep_ms(50);
                switch_on(m);
                switch_on_again[i] = false;
                sleep_ms(50);
                // Drain residual param ack packets
                while (bus_->read_all(rx_buf, sizeof(rx_buf)) > 0) {}
                parser_.clear();
                param_resp_count[i] = 0;
            }

            if (switch_on_again[i]) {
                std::fprintf(stderr, "%s  [init round %d] motor %zu (%s) is not on (state code 0x%X) - "
                             "switching it on again\n", arm_prefix_.c_str(), round, i, m.name.c_str(),
                             static_cast<unsigned>(not_on_code[i]));
                switch_on(m, cfg_.clear_errors_on_start);
                switch_on_again[i] = false;
                while (bus_->read_all(rx_buf, sizeof(rx_buf)) > 0) {}
                parser_.clear();
            }

            build_refresh_frame(frame, m.slave_id);
            size_t n = exchange(frame, rx_buf, sizeof(rx_buf), 10000);
            std::fprintf(stderr, "%s  [init round %d] refresh motor %zu (%s): rx %zu bytes\n", arm_prefix_.c_str(),
                         round, i, m.name.c_str(), n);
            if (n > 0) {
                parser_.feed(rx_buf, n);
                parser_.extract(packets);
            }
        }

        for (const auto& pkt : packets) {
            uint32_t can_id = decode_can_id(pkt.data());
            uint8_t cmd = decode_cmd(pkt.data());
            if (cmd != 0x11) {
                std::fprintf(stderr, "%s  [init] skip packet can_id=0x%03X cmd=0x%02X (not motor state)\n", arm_prefix_.c_str(), can_id, cmd);
                continue;
            }
            if (is_param_response(pkt.data())) {
                std::fprintf(stderr, "%s  [init] skip param response can_id=0x%03X\n", arm_prefix_.c_str(), can_id);
                // Track which motor is stuck
                for (size_t i = 0; i < 6; ++i) {
                    if (got_initial[i]) continue;
                    const auto& m = cfg_.motors[i];
                    if ((reply_by_slave_id_ && can_id == m.slave_id) || can_id == m.master_id ||
                        (can_id == 0 && decode_response_id(pkt.data()) == (m.master_id & 0x0F))) {
                        ++param_resp_count[i];
                        break;
                    }
                }
                continue;
            }

            for (size_t i = 0; i < 6; ++i) {
                if (got_initial[i]) continue;
                const auto& m = cfg_.motors[i];
                bool match = (reply_by_slave_id_ && can_id == m.slave_id) ||
                             (can_id == m.master_id) ||
                             (can_id == 0 && decode_response_id(pkt.data()) == (m.master_id & 0x0F));
                if (match) {
                    const uint8_t code = decode_motor_status(pkt.data()).err;
                    if (cfg_.clear_errors_on_start && code != 1) {
                        // It answers but is off or holds a fault: not a joint to command.
                        not_on_code[i] = code;
                        switch_on_again[i] = true;
                        break;
                    }
                    not_on_code[i] = 0;
                    auto st = decode_motor_state(pkt.data(), limits(i));
                    if (cfg_.wrap_start_position) {
                        const double mid = 0.5 * (cfg_.joint_pos_limits[2 * i] + cfg_.joint_pos_limits[2 * i + 1]);
                        pos_offset_[i] = whole_turns(st.q, mid);
                    }
                    state_buf_.pos[i] = static_cast<double>(st.q) - pos_offset_[i];
                    state_buf_.vel[i] = st.dq;
                    state_buf_.torque[i] = st.tau;
                    got_initial[i] = true;
                    ++total_got;
                    std::fprintf(stderr, "%s  %s initial pos=%.4f vel=%.4f tau=%.4f (matched can_id=0x%03X)\n", arm_prefix_.c_str(),
                                 m.name.c_str(), state_buf_.pos[i], st.dq, st.tau, can_id);
                    break;
                }
            }
        }
    }

    if (total_got < cfg_.min_motors_required) {
        // Disable motors we already enabled before throwing
        for (size_t i = 0; i < 6 && !cfg_.keep_on_after_failed_start; ++i) {
            build_disable_frame(frame, cfg_.motors[i].slave_id);
            exchange(frame, rx_buf, sizeof(rx_buf), 50000, true);
        }

        char hex_buf[16];
        std::ostringstream msg;
        msg << "Motor initialization failed: only " << total_got
            << "/6 arm motors responded (minimum required: "
            << cfg_.min_motors_required
            << "). Check that motors are powered on and CAN bus is connected.";
        for (size_t i = 0; i < 6; ++i) {
            if (!got_initial[i]) {
                std::snprintf(hex_buf, sizeof(hex_buf), "0x%02X", cfg_.motors[i].master_id);
                msg << "\n  MISSING: " << cfg_.motors[i].name
                    << " (slave=" << cfg_.motors[i].slave_id
                    << " master=" << hex_buf << ")";
                if (not_on_code[i] != 0 || switch_on_again[i]) {
                    std::snprintf(hex_buf, sizeof(hex_buf), "0x%X", static_cast<unsigned>(not_on_code[i]));
                    msg << " answers but did not switch on, state code " << hex_buf;
                }
            }
        }
        throw std::runtime_error(msg.str());
    } else if (total_got < 6) {
        std::fprintf(stderr, "%sWARNING: only got initial state for %d/6 arm motors (min_required=%d)!\n", arm_prefix_.c_str(),
                     total_got, cfg_.min_motors_required);
        for (size_t i = 0; i < 6; ++i) {
            if (!got_initial[i]) {
                std::fprintf(stderr, "%s  MISSING: %s (slave=%d master=0x%02X) — pos will be 0!\n", arm_prefix_.c_str(),
                             cfg_.motors[i].name.c_str(), cfg_.motors[i].slave_id,
                             cfg_.motors[i].master_id);
            }
        }
    } else {
        std::fprintf(stderr, "%sAll 6 arm motors initial state read successfully\n", arm_prefix_.c_str());
    }

    // A joint that stands outside its range: the loop would pull it to its limit. Refused
    // here, before the loop thread exists, so nothing is driven.
    if (cfg_.start_limit_slack >= 0.0) {
        for (size_t i = 0; i < 6; ++i) {
            if (!got_initial[i]) continue;
            const double lo = cfg_.joint_pos_limits[2 * i];
            const double hi = cfg_.joint_pos_limits[2 * i + 1];
            const double q = state_buf_.pos[i];
            if (q >= lo - cfg_.start_limit_slack && q <= hi + cfg_.start_limit_slack) continue;
            for (size_t k = 0; k < 6 && !cfg_.keep_on_after_failed_start; ++k) {
                build_disable_frame(frame, cfg_.motors[k].slave_id);
                exchange(frame, rx_buf, sizeof(rx_buf), 50000, true);
            }
            char text[320];
            std::snprintf(text, sizeof(text),
                          "Motor initialization failed: %s stands at %+.2f rad, outside its range "
                          "(%+.2f to %+.2f rad). Nothing was driven. Support the arm, move the joint "
                          "into its range by hand, then start again.",
                          cfg_.motors[i].name.c_str(), q, lo, hi);
            throw std::runtime_error(text);
        }
    }

    parser_.clear();
}

void RtControlLoop::calibrate_gripper() {
    if (cfg_.motors.size() < 7) return;
    const auto& gm = cfg_.motors[6];

    uint8_t frame[30];
    uint8_t rx_buf[256];
    const MotorLimits lim = limits(6);

    build_switch_mode_frame(frame, gm.slave_id, 3);  // VEL
    exchange(frame, rx_buf, sizeof(rx_buf), 100000);

    build_enable_frame(frame, gm.slave_id);
    exchange(frame, rx_buf, sizeof(rx_buf), 100000);

    std::fprintf(stderr, "%sGripper calibrating (opening until torque spike)...\n", arm_prefix_.c_str());
    std::vector<std::array<uint8_t, RX_PACKET_LEN>> packets;
    int cal_iterations = 0;
    constexpr int MAX_CAL_ITERATIONS = 2000;  // ~10s at 5ms per iteration
    constexpr float TORQUE_THRESHOLD = 0.7f;  // match Python threshold
    constexpr float CAL_VELOCITY = 5.0f;      // gentle homing speed

    const uint64_t cal_deadline_ns = now_ns() +
        static_cast<uint64_t>(cfg_.gripper_cal_timeout_s * 1e9);

    // Send VEL command ONCE to start the gripper moving (open direction)
    build_vel_frame(frame, gm.slave_id, CAL_VELOCITY);
    exchange(frame, rx_buf, sizeof(rx_buf), 5000);

    // Poll with refresh frames to read torque (like Python version)
    while (cal_iterations < MAX_CAL_ITERATIONS && now_ns() < cal_deadline_ns) {
        build_refresh_frame(frame, gm.slave_id);
        size_t n = exchange(frame, rx_buf, sizeof(rx_buf), 10000);

        if (n > 0) {
            parser_.feed(rx_buf, n);
            packets.clear();
            parser_.extract(packets);

            for (const auto& pkt : packets) {
                if (decode_cmd(pkt.data()) == 0x11) {
                    auto st = decode_motor_state(pkt.data(), lim);
                    ++cal_iterations;
                    if (cal_iterations % 20 == 0) {
                        std::fprintf(stderr, "%s  gripper cal [%d/%d]: pos=%.3f tau=%.3f (threshold=%.1f)\n", arm_prefix_.c_str(),
                                     cal_iterations, MAX_CAL_ITERATIONS, st.q, st.tau, TORQUE_THRESHOLD);
                    }
                    if (st.tau > TORQUE_THRESHOLD) {
                        build_vel_frame(frame, gm.slave_id, 0.0f);
                        exchange(frame, rx_buf, sizeof(rx_buf), 50000);
                        build_disable_frame(frame, gm.slave_id);
                        exchange(frame, rx_buf, sizeof(rx_buf), 100000);
                        build_set_zero_frame(frame, gm.slave_id);
                        exchange(frame, rx_buf, sizeof(rx_buf), 200000);
                        sleep_ms(200);

                        // Back off slightly from the hard stop so the open
                        // position is force-free.  cfg_.gripper_open_pos is
                        // a small offset (default 0.0) in the close direction
                        // (negative = towards closed).
                        gripper_open_pos_ = cfg_.gripper_open_pos;

                        build_enable_frame(frame, gm.slave_id);
                        exchange(frame, rx_buf, sizeof(rx_buf), 100000);
                        goto calibration_done;
                    }
                }
            }
        }
        sleep_ms(10);  // match Python's time.sleep(0.01)
    }

    // Timeout — stop gripper and throw
    build_vel_frame(frame, gm.slave_id, 0.0f);
    exchange(frame, rx_buf, sizeof(rx_buf), 50000);
    build_disable_frame(frame, gm.slave_id);
    exchange(frame, rx_buf, sizeof(rx_buf), 100000);
    {
        std::string msg = "Gripper calibration timed out after " +
            std::to_string(cfg_.gripper_cal_timeout_s) + "s (" +
            std::to_string(cal_iterations) + " valid packets received). ";
        if (cal_iterations == 0) {
            msg += "No motor state packets were received — check that the gripper motor "
                   "(slave=" + std::to_string(gm.slave_id) + ") is powered on.";
        } else {
            msg += "Torque never exceeded threshold " + std::to_string(TORQUE_THRESHOLD) +
                   ". The gripper may be unobstructed or the threshold may need adjustment.";
        }
        throw std::runtime_error(msg);
    }

calibration_done:
    parser_.clear();

    build_switch_mode_frame(frame, gm.slave_id, 4);  // Torque_Pos
    exchange(frame, rx_buf, sizeof(rx_buf), 100000);

    // Read back actual position after set_zero + enable (like Python version)
    build_refresh_frame(frame, gm.slave_id);
    size_t n = exchange(frame, rx_buf, sizeof(rx_buf), 10000);
    if (n > 0) {
        std::vector<std::array<uint8_t, RX_PACKET_LEN>> pkts;
        parser_.feed(rx_buf, n);
        parser_.extract(pkts);
        for (const auto& pkt : pkts) {
            if (decode_cmd(pkt.data()) == 0x11) {
                auto st = decode_motor_state(pkt.data(), lim);
                state_buf_.pos[6] = st.q;
                state_buf_.vel[6] = st.dq;
                state_buf_.torque[6] = st.tau;
                // Use actual encoder reading + configured offset as open pos.
                // After set_zero, st.q is near 0.  The offset backs off from
                // the hard stop so the open position is force-free.
                gripper_open_pos_ = static_cast<double>(st.q) + cfg_.gripper_open_pos;
                std::fprintf(stderr, "%s  gripper read-back: pos=%.4f, open_pos=%.4f (offset=%.3f)\n", arm_prefix_.c_str(),
                             st.q, gripper_open_pos_.load(), cfg_.gripper_open_pos);
                break;
            }
        }
    }
    parser_.clear();
    std::fprintf(stderr, "%sGripper calibrated: open position = %f\n", arm_prefix_.c_str(), gripper_open_pos_.load());
}

// The gripper motor's state at start when the loop does not home it: switched on
// like a joint (it then gets empty MIT frames, so it gives no torque), read once.
bool RtControlLoop::write_gripper_mode(uint8_t mode) {
    const auto& gm = cfg_.motors[6];
    uint8_t frame[30];
    uint8_t rx_buf[256];
    gripper_mode_acked_.store(-1, std::memory_order_release);
    bool sent = true;
    const int limit = cfg_.unanswered_frame_limit;
    for (int attempt = 0; attempt < 3 && sent && gripper_mode_acked_.load() != mode; ++attempt) {
        if (limit > 0 && unanswered_ >= limit - 1) break;   // as exchange()
        build_switch_mode_frame(frame, gm.slave_id, mode);
        sent = bus_->write(frame, 30, 5000);
        const size_t n = sent ? bus_->read_with_timeout(rx_buf, sizeof(rx_buf), 20000) : 0;
        if (limit > 0 && sent) unanswered_ = n > 0 ? 0 : unanswered_ + 1;
        std::vector<std::array<uint8_t, RX_PACKET_LEN>> pkts;
        parser_.clear();
        parser_.feed(rx_buf, n);
        parser_.extract(pkts);
        for (const auto& pkt : pkts) {
            if (decode_cmd(pkt.data()) != 0x11 || !is_param_response(pkt.data())) continue;
            const ParamAck ack = decode_param_ack(pkt.data());
            if (ack.rid == 10 && ack.slave_id == (gm.slave_id & 0xFF)) {
                gripper_mode_acked_.store(static_cast<int>(ack.value), std::memory_order_release);
            }
        }
    }
    parser_.clear();
    const bool acked = gripper_mode_acked_.load() == mode;
    if (acked) gripper_mode_written_.store(mode, std::memory_order_release);
    return acked;
}

void RtControlLoop::read_gripper_start_state() {
    if (cfg_.motors.size() < 7) return;
    const auto& gm = cfg_.motors[6];
    const MotorLimits lim = limits(6);
    uint8_t frame[30];
    uint8_t rx_buf[256];
    uint8_t code = 0;
    bool answered = false;

    if (cfg_.gripper_mit_at_start) {
        // Off first: a motor that is still on in another mode would take the first MIT
        // frame for nothing and go on with its old command.
        build_disable_frame(frame, gm.slave_id);
        exchange(frame, rx_buf, sizeof(rx_buf), 10000);
        if (!write_gripper_mode(1)) {
            for (const auto& m : cfg_.motors) {
                if (cfg_.keep_on_after_failed_start) break;
                build_disable_frame(frame, m.slave_id);
                exchange(frame, rx_buf, sizeof(rx_buf), 50000, true);
            }
            throw std::runtime_error(
                "Motor initialization failed: the gripper motor (" + gm.name +
                ") did not take control mode 1 (MIT). Switch the arm's power off and on.");
        }
        std::fprintf(stderr, "%s  %s was in another control mode, now MIT (in its memory)\n",
                     arm_prefix_.c_str(), gm.name.c_str());
    }

    for (int round = 0; round < 8; ++round) {
        // From the second round on the motor answered without being on, or not at all.
        if (cfg_.clear_errors_on_start && round > 0) {
            build_clear_error_frame(frame, gm.slave_id);
            exchange(frame, rx_buf, sizeof(rx_buf), 10000);
        }
        build_enable_frame(frame, gm.slave_id);
        exchange(frame, rx_buf, sizeof(rx_buf), 100000);
        while (bus_->read_all(rx_buf, sizeof(rx_buf)) > 0) {}
        parser_.clear();

        build_refresh_frame(frame, gm.slave_id);
        const size_t n = exchange(frame, rx_buf, sizeof(rx_buf), 10000);
        std::vector<std::array<uint8_t, RX_PACKET_LEN>> pkts;
        parser_.feed(rx_buf, n);
        parser_.extract(pkts);
        for (const auto& pkt : pkts) {
            const uint32_t can_id = decode_can_id(pkt.data());
            if (decode_cmd(pkt.data()) != 0x11 || is_param_response(pkt.data())) continue;
            const bool match = (reply_by_slave_id_ && can_id == gm.slave_id) || (can_id == gm.master_id) ||
                               (can_id == 0 && decode_response_id(pkt.data()) == (gm.master_id & 0x0F));
            if (!match) continue;
            answered = true;
            code = decode_motor_status(pkt.data()).err;
            if (code != 1) continue;
            const auto st = decode_motor_state(pkt.data(), lim);
            // The gripper has no range here yet (set_gripper_range): counted from zero.
            if (cfg_.wrap_start_position) pos_offset_[6] = whole_turns(st.q, 0.0);
            state_buf_.pos[6] = static_cast<double>(st.q) - pos_offset_[6];
            state_buf_.vel[6] = st.dq;
            state_buf_.torque[6] = st.tau;
            parser_.clear();
            std::fprintf(stderr, "%s  %s initial pos=%.4f (resting, not homed by the loop)\n",
                         arm_prefix_.c_str(), gm.name.c_str(), state_buf_.pos[6]);
            return;
        }
    }
    parser_.clear();
    // Leave nothing switched on behind a start that failed.
    for (const auto& m : cfg_.motors) {
        if (cfg_.keep_on_after_failed_start) break;
        build_disable_frame(frame, m.slave_id);
        exchange(frame, rx_buf, sizeof(rx_buf), 50000, true);
    }
    char code_buf[16];
    std::snprintf(code_buf, sizeof(code_buf), "0x%X", static_cast<unsigned>(code));
    throw std::runtime_error(
        answered ? "Motor initialization failed: the gripper motor (" + gm.name +
                   ") answers but did not switch on, state code " + code_buf + "."
                 : "Motor initialization failed: the gripper motor (" + gm.name +
                   ", slave=" + std::to_string(gm.slave_id) + ") did not answer. "
                   "Check that it is powered on and its cable is connected.");
}

// --- RT thread ---
//
// Pipeline strategy: responses from cycle N arrive during cycle N+1.
//   1. Read whatever responses have arrived (from previous cycle's commands)
//   2. Parse and update state
//   3. Compute control
//   4. Send all 7 commands in a burst (fast — just copies to kernel buffer)
//   5. Sleep to next period
//
// This avoids blocking on tcdrain or read_with_timeout in the hot path.
// State is one cycle (4ms) behind, which is acceptable for impedance control.

void RtControlLoop::rt_thread_func() {
    rt_active_ = apply_rt_scheduling(cfg_.rt_priority, cfg_.rt_cpu_affinity, cfg_.rt_use_mlockall, cfg_.loop_hz);
    if (rt_active_) {
        std::fprintf(stderr, "%sRT scheduling active (SCHED_FIFO priority %d)\n", arm_prefix_.c_str(), cfg_.rt_priority);
    } else {
        // Keep the "RT scheduling not available" prefix — the DreamHub hub greps for
        // it to surface a clear operator warning in the web log.
        std::fprintf(stderr, "%sRT scheduling not available, using default scheduler "
                             "(jitter under load; grant rtprio/memlock via "
                             "utils/workstation_fixes/doctor.sh, then re-login)\n", arm_prefix_.c_str());
    }

    const uint64_t period_ns = static_cast<uint64_t>(1e9 / cfg_.loop_hz);
    const double target_us = 1e6 / cfg_.loop_hz;
    uint64_t next_wakeup = now_ns();

    std::array<double, 7> cur_pos = {};
    std::array<double, 7> cur_vel = {};
    std::array<double, 7> cur_torque = {};
    // The rest of each motor's last state reply (telemetry only; decoding them is
    // three byte copies per reply, no branch).
    std::array<uint8_t, 7> cur_err = {};
    std::array<uint8_t, 7> cur_t_mos = {};
    std::array<uint8_t, 7> cur_t_rotor = {};
    // Telemetry ring, or null (the default): the only per-cycle cost when off is
    // the null check before the slot is filled.
    TelemetryRing* const telem = telem_.get();
    uint32_t missed_periods = 0;

    for (int i = 0; i < 7; ++i) {
        cur_pos[static_cast<size_t>(i)] = state_buf_.pos[static_cast<size_t>(i)];
        cur_vel[static_cast<size_t>(i)] = state_buf_.vel[static_cast<size_t>(i)];
        cur_torque[static_cast<size_t>(i)] = state_buf_.torque[static_cast<size_t>(i)];
    }

    uint8_t tx_frame[30];
    uint8_t rx_buf[512];
    std::vector<std::array<uint8_t, RX_PACKET_LEN>> packets;

    std::array<double, 6> pos_lo, pos_hi;
    for (int i = 0; i < 6; ++i) {
        pos_lo[static_cast<size_t>(i)] = cfg_.joint_pos_limits[static_cast<size_t>(2 * i)];
        pos_hi[static_cast<size_t>(i)] = cfg_.joint_pos_limits[static_cast<size_t>(2 * i + 1)];
    }

    // The ranges each motor's frames are scaled with, fixed for the run.
    std::array<MotorLimits, 7> lim;
    for (size_t i = 0; i < 7; ++i) lim[i] = limits(i);

    // The gripper's speed limit is its motor's top speed (a DK1's DM4310: 30 rad/s).
    double gripper_vel_emit = static_cast<double>(lim[6].dq_max) * cfg_.emit_velocity_scale;
    double gripper_i_des_emit = cfg_.max_gripper_torque_nm / cfg_.torque_constant * cfg_.emit_current_scale;
    const bool strong_grip_on = cfg_.strong_gripper_torque_nm > 0.0;
    if (strong_grip_on) {
        gripper_i_des_emit = cfg_.strong_gripper_torque_nm / cfg_.torque_constant * cfg_.emit_current_scale;
        std::fprintf(stderr, "%sStrong grip ON: gripper limit %.2f Nm (base %.2f Nm), commands up to %.2f\n",
                     arm_prefix_.c_str(), cfg_.strong_gripper_torque_nm, cfg_.max_gripper_torque_nm,
                     gripper_cmd_max_);
    }

    // Gripper drive (set_gripper_drive). The control mode the motor is in: 4 once
    // calibrate_gripper() ran, else the MIT mode it is expected in at start.
    int gripper_mode_rt = cfg_.gripper_home_at_start ? 4 : 1;
    int gripper_mode_frames_left = 0;
    GripperMitCommand last_gmit;
    const double gripper_mit_tau_cap = std::max(cfg_.max_gripper_torque_nm, cfg_.strong_gripper_torque_nm);

    uint64_t loop_count = 0;

    // Comm loss state machine
    bool comm_error_disable_sent = false;
    int comm_error_disable_tries = 0;
    // The position last sent to each joint. A target never moves further from it in one
    // cycle than the slew limit, also where the range clamp would move it (a start or an
    // error reset with a joint outside its range): the joint then goes to its limit at the
    // slew rate, not in one cycle.
    std::array<double, 6> q_sent_prev = {};
    for (size_t i = 0; i < 6; ++i) q_sent_prev[i] = cur_pos[i];
    // The cycles in a row in which a joint's command did not reach its motor (step 10b).
    std::array<int, 6> missed_cycles = {};
    // cfg_.unanswered_frame_limit: 0 = frames are not counted.
    const int frame_budget = cfg_.unanswered_frame_limit;
    // TX watchdog: set when a frame write fails in the current cycle.
    bool cycle_tx_failed = false;

    // Last consistent command read. A seqlock read that stays torn for all its
    // retries (the writer preempted mid-write by this SCHED_FIFO thread on the
    // same core) reuses it. Starting from a default CommandBuffer instead once
    // commanded q=0 / gripper open for a cycle and logged the command's age as
    // the machine's uptime ("No command for 270569.42 s", bumblebee 2026-09-30).
    CommandBuffer last_cmd;
    for (int attempt = 0; attempt < 1000; ++attempt) {
        uint64_t s1 = cmd_seq_.load(std::memory_order_acquire);
        if (s1 & 1) continue;
        last_cmd = cmd_buf_;
        if (cmd_seq_.load(std::memory_order_acquire) == s1) break;
    }

    // Command-timeout watchdog: timestamp of the command we last warned about, so
    // the stale-command warning fires once per stale episode (re-arms when a fresh
    // command arrives with a new timestamp). RT-thread-local; no atomics needed.
    uint64_t last_stale_warn_cmd_ts = 0;

    // Warmup phase: send refresh frames for a few cycles to fill the pipeline
    // before sending MIT commands. This ensures cur_pos is populated from
    // actual motor feedback, not zeros.
    constexpr int WARMUP_CYCLES = 10;

    // TX watchdog, run after each cycle's sends: consecutive cycles with a failed
    // write latch the same comm-loss state as the RX watchdog. Lives in this
    // thread, so it only works because every write is deadline-bound.
    auto account_tx = [&]() {
        if (cycle_tx_failed) {
            ++health_rt_.consecutive_tx_fail_cycles;
        } else {
            health_rt_.consecutive_tx_fail_cycles = 0;
        }
        if (loop_count > WARMUP_CYCLES && !health_rt_.comm_loss &&
            health_rt_.consecutive_tx_fail_cycles >= cfg_.max_consecutive_tx_fail_cycles) {
            health_rt_.comm_loss = true;
            health_rt_.tx_stalled = true;
            comm_error_disable_sent = false;
            comm_error_disable_tries = 0;
            std::fprintf(stderr, "%s COMM ERROR: tx stalled - the adapter took no frame for %d "
                         "consecutive cycles, entering comm loss state (action=%s)\n",
                         cycle_tag(loop_count), health_rt_.consecutive_tx_fail_cycles,
                         cfg_.comm_loss_action == CommLossAction::DISABLE ? "DISABLE" : "HOLD");
        }
    };

    while (running_.load(std::memory_order_acquire)) {
        uint64_t t0 = now_ns();
        // How late this cycle woke against its schedule (telemetry).
        const int64_t wake_late_ns = static_cast<int64_t>(t0) - static_cast<int64_t>(next_wakeup);
        ++loop_count;
        bool debug = false;
        cycle_tx_failed = false;

        // 1. Read responses from PREVIOUS cycle (non-blocking — grab everything available)
        size_t total_rx = 0;
        for (int pass = 0; pass < 3; ++pass) {
            size_t n = bus_->read_all(rx_buf, sizeof(rx_buf));
            if (n == 0) break;
            total_rx += n;
            parser_.feed(rx_buf, n);
        }

        // Communication loss tracking
        health_rt_.total_rx_bytes += total_rx;
        if (total_rx == 0) {
            ++health_rt_.consecutive_empty_cycles;
        } else {
            health_rt_.consecutive_empty_cycles = 0;
        }

        // 2. Parse received packets and update motor state
        packets.clear();
        parser_.extract(packets);

        if (debug) {
            std::fprintf(stderr, "%s rx_bytes=%zu packets=%zu\n", cycle_tag(loop_count), total_rx, packets.size());
        }

        uint8_t motor_responded = 0;  // bitmask, bit i = motor i responded this cycle
        bool gripper_acked = false;   // the gripper motor acknowledged a control mode write

        for (const auto& pkt : packets) {
            uint32_t can_id = decode_can_id(pkt.data());
            uint8_t pkt_cmd = decode_cmd(pkt.data());
            if (pkt_cmd != 0x11) {
                if (debug) std::fprintf(stderr, "%s  skip pkt can_id=0x%03X cmd=0x%02X\n", arm_prefix_.c_str(), can_id, pkt_cmd);
                continue;
            }
            if (is_param_response(pkt.data())) {
                // The gripper motor acknowledging its control mode (set_gripper_drive).
                const ParamAck ack = decode_param_ack(pkt.data());
                if (ack.rid == 10 && cfg_.motors.size() >= 7 &&
                    ack.slave_id == (cfg_.motors[6].slave_id & 0xFF)) {
                    gripper_mode_acked_.store(static_cast<int>(ack.value), std::memory_order_release);
                    gripper_acked = true;
                }
                continue;
            }

            bool matched = false;
            for (size_t i = 0; i < cfg_.motors.size(); ++i) {
                const auto& m = cfg_.motors[i];
                bool match = (reply_by_slave_id_ && can_id == m.slave_id) ||
                             (can_id == m.master_id) ||
                             (can_id == 0 && decode_response_id(pkt.data()) == (m.master_id & 0x0F));
                if (match) {
                    auto st = decode_motor_state(pkt.data(), i < 7 ? lim[i] : limits_of(m));
                    cur_pos[i] = i < 7 ? static_cast<double>(st.q) - pos_offset_[i] : st.q;
                    cur_vel[i] = st.dq;
                    cur_torque[i] = st.tau;
                    if (i < 7) {
                        motor_responded |= (1u << i);
                        const MotorStatusBytes sb = decode_motor_status(pkt.data());
                        cur_err[i] = sb.err;
                        cur_t_mos[i] = sb.t_mos;
                        cur_t_rotor[i] = sb.t_rotor;
                    }
                    matched = true;
                    if (debug) {
                        std::fprintf(stderr, "%s  motor[%zu] %s: pos=%.4f vel=%.4f tau=%.4f (can_id=0x%03X)\n", arm_prefix_.c_str(),
                                     i, m.name.c_str(), st.q, st.dq, st.tau, can_id);
                    }
                    break;
                }
            }
            if (!matched && debug) {
                std::fprintf(stderr, "%s  UNMATCHED pkt can_id=0x%03X\n", arm_prefix_.c_str(), can_id);
            }
        }

        // Per-motor staleness tracking
        for (size_t i = 0; i < cfg_.motors.size() && i < 7; ++i) {
            if (motor_responded & (1u << i)) {
                health_rt_.motor_last_seen_cycle[i] = loop_count;
                health_rt_.motor_stale[i] = false;
            } else {
                if (loop_count - health_rt_.motor_last_seen_cycle[i] >=
                    static_cast<uint64_t>(cfg_.per_motor_stale_threshold)) {
                    health_rt_.motor_stale[i] = true;
                }
            }
            health_rt_.motor_state_code[i] = cur_err[i];
        }

        // A bus that answers nothing (cfg_.unanswered_frame_limit). A motor's answer means
        // that only the frames sent after the last one to it can still be without a reply.
        // Without room for a whole cycle's frames the cycle sends one frame to listen for a
        // motor, and with no room at all nothing. The watchdog below goes on counting empty
        // cycles either way.
        bool tx_cycle = true, tx_probe = false;
        if (frame_budget > 0) {
            for (size_t i = 0; i < 7; ++i) {
                if ((motor_responded & (1u << i)) || (i == 6 && gripper_acked)) {
                    unanswered_ = std::min(unanswered_, frames_since_[i]);
                }
            }
            tx_cycle = unanswered_ + kCycleFrames <= frame_budget;
            tx_probe = !tx_cycle && unanswered_ < frame_budget;
        }
        auto listen = [&]() {
            if (!tx_probe) return;
            build_refresh_frame(tx_frame, cfg_.motors[0].slave_id);
            send_frame(tx_frame, cycle_tx_failed);
        };

        // Comm error state machine (only active after warmup)
        if (loop_count > WARMUP_CYCLES) {
            if (!health_rt_.comm_loss) {
                if (health_rt_.consecutive_empty_cycles >= cfg_.max_consecutive_empty_cycles) {
                    health_rt_.comm_loss = true;
                    comm_error_disable_sent = false;
                    comm_error_disable_tries = 0;
                    std::fprintf(stderr, "%s COMM ERROR: %d consecutive empty cycles, "
                                 "entering comm loss state (action=%s)\n", cycle_tag(loop_count),
                                 health_rt_.consecutive_empty_cycles,
                                 cfg_.comm_loss_action == CommLossAction::DISABLE ? "DISABLE" : "HOLD");
                }
            }
        }

        // 3. Write state (seqlock) — so Python sees the latest even during computation
        {
            uint64_t s = state_seq_.load(std::memory_order_relaxed);
            state_seq_.store(s + 1, std::memory_order_release);
            state_buf_.pos = cur_pos;
            state_buf_.vel = cur_vel;
            state_buf_.torque = cur_torque;
            state_seq_.store(s + 2, std::memory_order_release);
        }

        // 3b. Also push to the timestamped state ring (used by get_state_at).
        //     Single producer (this RT thread), multiple readers (Python).
        //     The release-store of write_idx makes the slot's fields visible
        //     to any reader that observes the new index; readers verify they
        //     weren't lapped by re-reading write_idx after copying the slot.
        {
            const uint64_t idx = state_ring_write_idx_.load(std::memory_order_relaxed);
            RingSlot& r = state_ring_[idx % STATE_RING_SIZE];
            r.ts_mono_ns = now_ns();
            r.pos = cur_pos;
            r.vel = cur_vel;
            r.torque = cur_torque;
            state_ring_write_idx_.store(idx + 1, std::memory_order_release);
        }

        // Publish health state (seqlock)
        health_rt_.loop_count = loop_count;
        {
            uint64_t s = health_seq_.load(std::memory_order_relaxed);
            health_seq_.store(s + 1, std::memory_order_release);
            health_buf_ = health_rt_;
            health_seq_.store(s + 2, std::memory_order_release);
        }

        // During warmup, send refresh frames only (no MIT commands).
        // This populates cur_pos from actual motor feedback before we start controlling.
        if (loop_count <= WARMUP_CYCLES) {
            for (size_t i = 0; tx_cycle && i < cfg_.motors.size(); ++i) {
                const auto& m = cfg_.motors[i];
                build_refresh_frame(tx_frame, m.slave_id);
                send_frame(tx_frame, cycle_tx_failed);
            }
            if (!tx_cycle) listen();
            if (debug) {
                std::fprintf(stderr, "%s  [warmup %llu/%d] sent refresh frames, cur_pos=[", arm_prefix_.c_str(),
                             (unsigned long long)loop_count, WARMUP_CYCLES);
                for (int i = 0; i < 6; ++i) std::fprintf(stderr, "%.4f%s", cur_pos[static_cast<size_t>(i)], i<5?", ":"");
                std::fprintf(stderr, "]\n");
            }

            // At end of warmup, update command buffer and slew target to match actual positions
            if (loop_count == WARMUP_CYCLES) {
                uint64_t s = cmd_seq_.load(std::memory_order_relaxed);
                cmd_seq_.store(s + 1, std::memory_order_release);
                for (int i = 0; i < 6; ++i) {
                    cmd_buf_.q_des[static_cast<size_t>(i)] = cur_pos[static_cast<size_t>(i)];
                }
                cmd_buf_.timestamp_ns = now_ns();
                cmd_seq_.store(s + 2, std::memory_order_release);

                // Initialize slew target to actual motor positions
                for (int i = 0; i < 6; ++i) {
                    slew_target_[static_cast<size_t>(i)] = cur_pos[static_cast<size_t>(i)];
                    slew_step_prev_[static_cast<size_t>(i)] = 0.0;
                    q_sent_prev[static_cast<size_t>(i)] = cur_pos[static_cast<size_t>(i)];
                }

                // Reset comm counters so warmup's empty cycles don't trigger comm loss
                health_rt_.consecutive_empty_cycles = 0;

                std::fprintf(stderr, "%s  [warmup done] command buffer and slew target initialized to actual pos\n", arm_prefix_.c_str());
            }
            account_tx();

            uint64_t t1 = now_ns();
            double cycle_us = static_cast<double>(t1 - t0) / 1000.0;
            perf_.record(cycle_us, target_us);
            next_wakeup += period_ns;
            if (next_wakeup < t1) next_wakeup = t1 + period_ns;
            sleep_until_ns(next_wakeup);
            continue;
        }

        // The first cycle that sends commands ends the start's gap (max_start_gap_ms). Too
        // late: the thread ends here without a command, and start() refuses.
        if (cfg_.max_start_gap_ms > 0 && loop_ready_ns_.load(std::memory_order_relaxed) == 0) {
            const uint64_t t = now_ns();
            loop_ready_ns_.store(t, std::memory_order_release);
            if (t - first_on_ns_ > static_cast<uint64_t>(cfg_.max_start_gap_ms) * 1000000ULL) break;
        }

        // 4. Handle error reset request (from Python thread)
        if (error_reset_requested_.exchange(false, std::memory_order_acq_rel)) {
            safety_state_.damping_mode = false;
            safety_state_.overcurrent_count = 0;
            safety_state_.overspeed_count = 0;
            health_rt_.comm_loss = false;
            health_rt_.consecutive_empty_cycles = 0;
            health_rt_.tx_stalled = false;
            health_rt_.consecutive_tx_fail_cycles = 0;
            comm_error_disable_sent = false;
            comm_error_disable_tries = 0;
            // Snap slew target to current position to prevent jump after reset
            for (int i = 0; i < 6; ++i) {
                slew_target_[static_cast<size_t>(i)] = cur_pos[static_cast<size_t>(i)];
                slew_step_prev_[static_cast<size_t>(i)] = 0.0;
                q_sent_prev[static_cast<size_t>(i)] = cur_pos[static_cast<size_t>(i)];
            }
            error_reset_ack_.fetch_add(1, std::memory_order_release);
            std::fprintf(stderr, "%s Error reset acknowledged\n", cycle_tag(loop_count));
        }

        // 5. Read commands (seqlock); a read torn for every retry keeps last_cmd
        bool cmd_ok = false;
        for (int attempt = 0; attempt < 100 && !cmd_ok; ++attempt) {
            uint64_t s1 = cmd_seq_.load(std::memory_order_acquire);
            if (s1 & 1) continue;
            CommandBuffer snap = cmd_buf_;
            if (cmd_seq_.load(std::memory_order_acquire) == s1) {
                last_cmd = snap;
                cmd_ok = true;
            }
        }
        if (!cmd_ok) ++health_rt_.torn_command_reads;
        const CommandBuffer& cmd = last_cmd;

        // 6. Watchdog
        // On a stale command, KEEP HOLDING the last commanded target (cmd.q_des, which
        // the seqlock carries forward) at full stiffness + gravity comp — do NOT reset
        // to the current position. Resetting made the arm track its own droop and sag
        // under an unmodelled end-effector payload during long command gaps (e.g. a
        // diffusion policy's denoising step); holding the last target freezes it in
        // place until the next command. Mirrors upstream ff4bc62 (Python pos_vel path).
        // Underflow-safe age: the Python command thread writes timestamp_ns = now_ns()
        // asynchronously (~50 Hz), so a command landing AFTER this cycle's t0 was sampled
        // but read in the same cycle has timestamp_ns > t0. An unsigned t0 - timestamp_ns
        // would then wrap to ~2^64 ns (~584 yr) and trip a false timeout (logging the
        // tell-tale "18446744073.71 s"). Such a command is fresh by definition → age 0.
        uint64_t cmd_age_ns = (t0 > cmd.timestamp_ns) ? (t0 - cmd.timestamp_ns) : 0;
        double cmd_age_s = static_cast<double>(cmd_age_ns) / 1e9;
        if (cmd_age_s > cfg_.command_timeout_s) {
            if (cmd.timestamp_ns != last_stale_warn_cmd_ts) {
                std::fprintf(stderr,
                             "%s No command for %.2f s — holding last commanded target\n",
                             cycle_tag(loop_count), cmd_age_s);
                last_stale_warn_cmd_ts = cmd.timestamp_ns;
            }
        }

        // 7. Slew rate limiting + optional acceleration guard (slew.h)
        // The guard's speed before this cycle's step, for a joint whose command is not
        // written (step 10b).
        const std::array<double, 6> slew_step_before = slew_step_prev_;
        for (int i = 0; i < 6; ++i) {
            const size_t j = static_cast<size_t>(i);
            double max_delta = cfg_.max_pos_delta_per_cycle[j];
            if (max_delta > 0.0) {
                double diff = cmd.q_des[j] - slew_target_[j];
                // Guard toggled off ⇒ max_accel = 0.0 (slew_step's disable path).
                // slew_step_prev_ keeps updating every cycle regardless, so no
                // reset is needed on toggle — resetting would stall an in-flight
                // motion at zero step when the guard is re-enabled mid-move.
                const double max_accel =
                    accel_guard_enabled_.load(std::memory_order_relaxed)
                        ? cfg_.max_accel_per_cycle2[j] : 0.0;
                double step = slew_step(diff, slew_step_prev_[j], max_delta, max_accel);
                slew_step_prev_[j] = step;
                slew_target_[j] += step;
            } else {
                // Rate limiting disabled for this joint — pass through
                slew_target_[j] = cmd.q_des[j];
                slew_step_prev_[j] = 0.0;
            }
        }

        // 8. Gravity compensation
        std::array<double, 6> tau_ff = {};
        if (grav_comp_.is_loaded()) {
            grav_comp_.compute(cur_pos.data(), tau_ff.data());
            for (int i = 0; i < 6; ++i) {
                tau_ff[static_cast<size_t>(i)] *=
                    cfg_.gravity_comp_scale * cfg_.gravity_comp_joint_scale[static_cast<size_t>(i)];
            }
        }

        // 9. Safety (uses slew-limited target, not raw q_des)
        std::array<double, 6> kp = cfg_.default_kp;
        std::array<double, 6> q_des;
        std::copy(slew_target_.begin(), slew_target_.end(), q_des.begin());
        apply_safety(cur_pos.data(), cur_vel.data(), cur_torque.data(),
                     q_des.data(), kp.data(), tau_ff.data(),
                     pos_lo.data(), pos_hi.data(),
                     cfg_.joint_torque_limits.data(), cfg_.joint_velocity_limits.data(),
                     cfg_.limit_buffer,
                     cfg_.overcurrent_threshold, cfg_.overspeed_threshold,
                     6, safety_state_);

        // The range clamp must not make a step: a target further from the last one than the
        // slew limit goes there at the slew rate. Within the range consecutive targets are
        // never further apart than that, so this changes nothing there (the tolerance is for
        // the rounding of that difference). Not in damping mode, whose target is the
        // joint's own position at zero stiffness.
        // "The last one" is the last target a motor was sent, see step 10b for the cycles
        // in which a joint's command does not reach its motor.
        for (size_t i = 0; i < 6; ++i) {
            const double max_delta = cfg_.max_pos_delta_per_cycle[i];
            if (max_delta > 0.0 && !safety_state_.damping_mode) {
                const double d = q_des[i] - q_sent_prev[i];
                if (std::abs(d) > max_delta * (1.0 + 1e-9) + 1e-12) {
                    q_des[i] = q_sent_prev[i] + std::copysign(max_delta, d);
                }
            }
        }

        // Update health with safety state
        health_rt_.damping_mode = safety_state_.damping_mode;
        health_rt_.overcurrent_count = safety_state_.overcurrent_count;
        health_rt_.overspeed_count = safety_state_.overspeed_count;

        if (debug) {
            std::fprintf(stderr, "  %s q_des=[", cycle_tag(loop_count));
            for (int i = 0; i < 6; ++i) std::fprintf(stderr, "%.4f%s", q_des[static_cast<size_t>(i)], i<5?", ":"");
            std::fprintf(stderr, "] cur_pos=[");
            for (int i = 0; i < 6; ++i) std::fprintf(stderr, "%.4f%s", cur_pos[static_cast<size_t>(i)], i<5?", ":"");
            std::fprintf(stderr, "] tau_ff=[");
            for (int i = 0; i < 6; ++i) std::fprintf(stderr, "%.3f%s", tau_ff[static_cast<size_t>(i)], i<5?", ":"");
            std::fprintf(stderr, "] cmd_age=%.3fs\n", cmd_age_s);
        }

        // 10. Send commands — gated by comm error state
        double gripper_q_sent = std::numeric_limits<double>::quiet_NaN();
        std::array<bool, 6> target_written = {};   // this cycle's target reached the adapter
        if (health_rt_.comm_loss) {
            if (cfg_.comm_loss_action == CommLossAction::DISABLE && !comm_error_disable_sent) {
                // Send disable frames ONCE when first entering error state. Into a bus
                // that answers nothing (tx_cycle false) they wait for a reply first.
                bool all_out = tx_cycle;
                for (size_t i = 0; tx_cycle && i < cfg_.motors.size(); ++i) {
                    build_disable_frame(tx_frame, cfg_.motors[i].slave_id);
                    if (!send_frame(tx_frame, cycle_tx_failed)) all_out = false;
                }
                if (!tx_cycle) {
                    listen();
                } else if (all_out || comm_error_disable_tries >= cfg_.comm_loss_disable_retries) {
                    // Done, or the adapter refused them as often as the config allows
                    // (comm_loss_disable_retries, 0: they are sent once either way).
                    if (!all_out && cfg_.comm_loss_disable_retries > 0) {
                        std::fprintf(stderr, "%s COMM ERROR: the adapter did not take the switch-off "
                                     "frames in %d tries\n", cycle_tag(loop_count),
                                     comm_error_disable_tries + 1);
                    }
                    comm_error_disable_sent = true;
                } else {
                    ++comm_error_disable_tries;
                }
            } else if (cfg_.comm_loss_action == CommLossAction::HOLD && !tx_cycle) {
                listen();
            } else if (cfg_.comm_loss_action == CommLossAction::HOLD) {
                // Send MIT with kp=0 (damping only) to gently decelerate
                for (size_t i = 0; i < 6 && i < cfg_.motors.size(); ++i) {
                    const auto& m = cfg_.motors[i];
                    build_mit_frame(tx_frame, m.slave_id,
                                   0.0f,  // kp = 0
                                   static_cast<float>(cfg_.default_kd[i]),
                                   static_cast<float>(cur_pos[i] + pos_offset_[i]),
                                   0.0f, 0.0f, lim[i]);
                    send_frame(tx_frame, cycle_tx_failed);
                }
            }
            // In DISABLE mode after first cycle: send nothing (motors already disabled)
        } else if (!tx_cycle) {
            // Nothing answered the last frames: no commands into this bus, see above.
            listen();
        } else {
            // Normal operation — send MIT frames for arm joints
            for (size_t i = 0; i < 6 && i < cfg_.motors.size(); ++i) {
                const auto& m = cfg_.motors[i];
                build_mit_frame(tx_frame, m.slave_id,
                               static_cast<float>(kp[i]),
                               static_cast<float>(cfg_.default_kd[i]),
                               static_cast<float>(q_des[i] + pos_offset_[i]),
                               0.0f,
                               static_cast<float>(tau_ff[i]),
                               lim[i]);
                target_written[i] = send_frame(tx_frame, cycle_tx_failed);
            }

            if (cfg_.motors.size() >= 7) {
                const auto& gm = cfg_.motors[6];
                const int drive = gripper_drive_.load(std::memory_order_acquire);
                const bool position = drive == static_cast<int>(GripperDrive::POSITION);
                // The motor's control mode follows the drive: written when it changes,
                // three cycles in a row (the write is idempotent, a frame can be lost).
                const int want_mode = position ? 4 : 1;
                if (want_mode != gripper_mode_rt) {
                    gripper_mode_rt = want_mode;
                    gripper_mode_frames_left = 3;
                    gripper_mode_written_.store(want_mode, std::memory_order_release);
                }
                // With a frame limit only while there is room for it and the command after it.
                if (gripper_mode_frames_left > 0 && (frame_budget <= 0 || unanswered_ + 2 <= frame_budget)) {
                    --gripper_mode_frames_left;
                    build_switch_mode_frame(tx_frame, gm.slave_id, static_cast<uint8_t>(want_mode));
                    send_frame(tx_frame, cycle_tx_failed);
                }
                if (position) {
                    const double open_pos = gripper_open_pos_.load(std::memory_order_acquire);
                    double gripper_q = open_pos +
                        cmd.gripper_des * (gripper_closed_pos_.load(std::memory_order_acquire) - open_pos);
                    gripper_q_sent = gripper_q;
                    if (pos_offset_[6] != 0.0) gripper_q += pos_offset_[6];
                    build_emit_frame(tx_frame, gm.slave_id,
                                    static_cast<float>(gripper_q),
                                    static_cast<float>(gripper_vel_emit),
                                    static_cast<float>(gripper_i_des_emit));
                    send_frame(tx_frame, cycle_tx_failed);
                } else {
                    // REST: an empty MIT frame, no torque. MIT: the caller's command while
                    // it is fresh (a caller that died must not leave the gripper pushing).
                    double g_kp = 0.0, g_kd = 0.0, g_q = cur_pos[6], g_dq = 0.0, g_tau = 0.0;
                    if (drive == static_cast<int>(GripperDrive::MIT)) {
                        for (int attempt = 0; attempt < 100; ++attempt) {
                            uint64_t s1 = gmit_seq_.load(std::memory_order_acquire);
                            if (s1 & 1) continue;
                            GripperMitCommand snap = gmit_buf_;
                            if (gmit_seq_.load(std::memory_order_acquire) == s1) {
                                last_gmit = snap;
                                break;
                            }
                        }
                        const uint64_t age_ns = t0 > last_gmit.timestamp_ns ? t0 - last_gmit.timestamp_ns : 0;
                        if (last_gmit.timestamp_ns != 0 &&
                            static_cast<double>(age_ns) / 1e9 <= cfg_.command_timeout_s) {
                            g_kp = last_gmit.kp;
                            g_kd = last_gmit.kd;
                            g_q = last_gmit.q;
                            g_dq = last_gmit.dq;
                            g_tau = std::clamp(last_gmit.tau, -gripper_mit_tau_cap, gripper_mit_tau_cap);
                        }
                    }
                    build_mit_frame(tx_frame, gm.slave_id,
                                   static_cast<float>(g_kp), static_cast<float>(g_kd),
                                   static_cast<float>(g_q + pos_offset_[6]),
                                   static_cast<float>(g_dq), static_cast<float>(g_tau), lim[6]);
                    send_frame(tx_frame, cycle_tx_failed);
                }
            }
        }

        account_tx();

        // 10b. The last target each joint's motor was sent, which the next cycle's step is
        // counted from (step 9). On every arm and bus: a joint whose command was not written
        // this cycle (the adapter refused the write, no commands into a bus that answers
        // nothing, comm loss) keeps its last one, and its slew target waits there. Else the
        // slew target would run on unseen: the first command after the gap would ask for all
        // of that way in one step.
        // The acceleration guard keeps the speed the joint had (for it the cycle did not
        // happen), so a single frame an adapter does not take costs that joint one cycle
        // and no new ramp, and a write that fails in the middle of a cycle does not put the
        // joints after it out of step with the ones before. After
        // kMissedCyclesBeforeRest cycles in a row the joint has stopped at its last target,
        // and going on at the old speed would be the step in speed the guard is there to
        // prevent: then it starts from rest.
        for (size_t i = 0; i < 6; ++i) {
            if (target_written[i]) {
                q_sent_prev[i] = q_des[i];
                missed_cycles[i] = 0;
            } else {
                slew_target_[i] = q_sent_prev[i];
                if (missed_cycles[i] < kMissedCyclesBeforeRest) ++missed_cycles[i];
                slew_step_prev_[i] =
                    missed_cycles[i] >= kMissedCyclesBeforeRest ? 0.0 : slew_step_before[i];
            }
        }

        // 11. Record perf
        uint64_t t1 = now_ns();
        double cycle_us = static_cast<double>(t1 - t0) / 1000.0;
        perf_.record(cycle_us, target_us);

        // 11b. Telemetry: one slot per cycle, from values this cycle already has.
        if (telem) {
            TelemetrySlot& r = telem->next_slot();
            r.t_ns = t0;
            r.loop_count = loop_count;
            r.cmd_ts_ns = cmd.timestamp_ns;
            r.cycle_us = static_cast<float>(cycle_us);
            r.wake_late_us = static_cast<float>(static_cast<double>(wake_late_ns) / 1000.0);
            for (size_t i = 0; i < 7; ++i) {
                r.pos[i] = static_cast<float>(cur_pos[i]);
                r.vel[i] = static_cast<float>(cur_vel[i]);
                r.torque[i] = static_cast<float>(cur_torque[i]);
                r.t_mos[i] = cur_t_mos[i];
                r.t_rotor[i] = cur_t_rotor[i];
                r.err[i] = cur_err[i];
            }
            for (size_t j = 0; j < 6; ++j) {
                r.q_cmd[j] = static_cast<float>(cmd.q_des[j]);
                r.q_slew[j] = static_cast<float>(slew_target_[j]);
                r.q_sent[j] = static_cast<float>(q_des[j]);
                r.kp_sent[j] = static_cast<float>(kp[j]);
                r.tau_ff[j] = static_cast<float>(tau_ff[j]);
            }
            r.gripper_cmd = static_cast<float>(cmd.gripper_des);
            r.gripper_q_sent = static_cast<float>(gripper_q_sent);
            const double g_open = gripper_open_pos_.load(std::memory_order_acquire);
            const double g_range = gripper_closed_pos_.load(std::memory_order_acquire) - g_open;
            r.gripper_pos_norm = std::abs(g_range) > 1e-6
                ? static_cast<float>(std::clamp((cur_pos[6] - g_open) / g_range, 0.0, gripper_obs_max_))
                : 0.0f;
            r.missed_periods = missed_periods;
            r.rx_bytes = static_cast<uint32_t>(total_rx);
            r.overcurrent_count = static_cast<uint16_t>(std::clamp(health_rt_.overcurrent_count, 0, 65535));
            r.overspeed_count = static_cast<uint16_t>(std::clamp(health_rt_.overspeed_count, 0, 65535));
            r.empty_cycles = static_cast<uint16_t>(std::clamp(health_rt_.consecutive_empty_cycles, 0, 65535));
            uint8_t stale = 0;
            for (size_t i = 0; i < 7; ++i) {
                if (health_rt_.motor_stale[i]) stale |= static_cast<uint8_t>(1u << i);
            }
            r.responded = motor_responded;
            r.stale = stale;
            uint8_t flags = 0;
            if (health_rt_.damping_mode) flags |= TF_DAMPING;
            if (health_rt_.comm_loss) flags |= TF_COMM_LOSS;
            if (health_rt_.tx_stalled) flags |= TF_TX_STALLED;
            if (cycle_tx_failed) flags |= TF_TX_FAILED;
            if (!cmd_ok) flags |= TF_CMD_TORN;
            if (cmd_age_s > cfg_.command_timeout_s) flags |= TF_CMD_STALE;
            if (accel_guard_enabled_.load(std::memory_order_relaxed)) flags |= TF_ACCEL_GUARD;
            r.flags = flags;
            telem->publish();
        }

        // 12. Sleep to next period
        next_wakeup += period_ns;
        if (next_wakeup < t1) {
            next_wakeup = t1 + period_ns;
            ++missed_periods;
        }
        sleep_until_ns(next_wakeup);
    }
    bus_silent_ = frame_budget > 0 && health_rt_.consecutive_empty_cycles >= 2;
    thread_exited_.store(true, std::memory_order_release);
}

} // namespace trlc
