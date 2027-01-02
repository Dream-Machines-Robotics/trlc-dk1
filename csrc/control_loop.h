#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "dm_protocol.h"
#include "gravity_comp.h"
#include "latest.h"
#include "motor_defs.h"
#include "perf_counters.h"
#include "safety.h"
#include "motor_bus.h"
#include "telemetry.h"

namespace trlc {

enum class CommLossAction : int {
    HOLD = 0,     // Send MIT with kp=0 (damping only) — motors gently brake
    DISABLE = 1,  // Send disable frames to all motors — motors go limp
};

// A joint whose command did not reach its motor for this many cycles in a row starts again
// from rest under the acceleration guard. Up to there it goes on at the speed it had.
// Five cycles are 20 ms at 250 Hz: a frame or two that an adapter does not take (a DK1's
// serial board has 500 microseconds for a write) are over before the motor, which holds its
// last target, has slowed down, and a new ramp there would make the arm jerky and slow with
// the guard on. After 20 ms the motor stands, and the gaps this is for (a bus that is quiet,
// a CAN interface that is down) are longer than that.
constexpr int kMissedCyclesBeforeRest = 5;

// What the loop sends to the gripper motor each cycle (set_gripper_drive).
enum class GripperDrive : int {
    POSITION = 0,  // target position with a speed and a current limit (motor mode 4)
    REST = 1,      // no torque: an empty MIT frame, which keeps the motor's CAN timeout fed
    MIT = 2,       // the MIT command of command_gripper_mit, to find the gripper's stops
};

struct RtLoopConfig {
    // The device of the arm's bus: a tty for the "serial" transport, a CAN interface
    // name (can_follower_l) for "socketcan".
    std::string serial_port = "/dev/ttyACM0";
    // How the motors are reached (motor_bus.h): "serial" = a serial USB-CAN board,
    // "socketcan" = a USB-CAN adapter that Linux shows as a CAN interface.
    std::string transport = "serial";
    // Which arm this loop drives ("left"/"right"; empty for a single arm). Prefixes
    // every RT-thread log line ("[left cycle 123] ...") so a bimanual log says
    // which arm lost its bus.
    std::string label;
    double loop_hz = 250.0;

    std::vector<MotorDescriptor> motors;  // 7 entries (6 arm + gripper)

    std::array<double, 6> default_kp = {80, 70, 60, 20, 20, 10};
    std::array<double, 6> default_kd = {5, 5, 4, 1, 1, 1};

    // Flat [lo0,hi0,lo1,hi1,...] for 6 joints
    std::array<double, 12> joint_pos_limits = {
        -3.14159265, 3.14159265,   // joint_1
        -3.14159265, 3.14159265,   // joint_2
        -3.14159265, 3.14159265,   // joint_3
        -1.74532925, 1.74532925,   // joint_4 (100 deg)
        -1.57079633, 1.57079633,   // joint_5 (90 deg)
        -3.14159265, 3.14159265,   // joint_6
    };
    std::array<double, 6> joint_torque_limits = {28, 28, 28, 10, 10, 10};
    std::array<double, 6> joint_velocity_limits = {5.0, 5.0, 5.0, 15.0, 15.0, 15.0};
    double limit_buffer = 0.05;

    std::string model_path;  // URDF/XML for gravity comp, empty = disabled
    double gravity_comp_scale = 1.0;
    // Per joint, on top of gravity_comp_scale: how much of the model's gravity torque
    // a joint gets (an arm whose maker found that its model under- or overestimates a joint).
    std::array<double, 6> gravity_comp_joint_scale = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

    double command_timeout_s = 0.5;
    int overcurrent_threshold = 20;
    int overspeed_threshold = 5;

    // Motor initialization
    int min_motors_required = 6;          // throw if fewer arm motors respond
    // Wait after the bus is opened before the first frame (a serial board needs it).
    int open_settle_ms = 500;
    // Write MIT into the control mode register of the six joints at start (in the
    // motor's memory, not its flash). Off for motors that are known to be in MIT
    // already: then start() writes nothing to a joint.
    bool write_joint_mode_on_start = true;
    // Clear the latched fault of a motor that answers the switch-on without being on,
    // then switch it on again. A motor with a CAN timeout reports "communication lost"
    // once no frame came for that long and ignores enable until the fault is cleared.
    // A motor that is on already is never sent a clear.
    bool clear_errors_on_start = false;
    // Count every motor's position from the turn it is in at start: a whole number of
    // turns is taken off, so a motor whose counter sits a turn away still reads
    // within (-pi, pi] at start. The loop, its limits and its callers all see that
    // position. Off: the motor's own reading.
    bool wrap_start_position = false;

    // Gripper
    // start() finds the open stop itself: it drives the gripper open at constant
    // speed until the torque rises, STORES that position as the motor's zero, and
    // switches the motor to mode 4. Off: start() writes and moves nothing on the
    // gripper motor, it begins in GripperDrive::REST, and the caller finds the stops
    // with the loop running (set_gripper_drive, command_gripper_mit, set_gripper_range).
    // gripper_open_pos and gripper_closed_pos are then motor positions until
    // set_gripper_range replaces them.
    bool gripper_home_at_start = true;
    // On stop(), a gripper motor that this loop switched to mode 4 is switched off and
    // set back to this control mode (1 = MIT), in the motor's memory. 0 = left as it is.
    int gripper_mode_on_stop = 0;
    // Only without gripper_home_at_start: the caller read another control mode than MIT
    // from the gripper motor (a run that was killed left it in mode 4). start() then
    // switches the motor off and writes MIT into its memory before it is switched on.
    bool gripper_mit_at_start = false;
    // A start that fails switches every motor off again. True: it leaves them as they
    // are. For an arm whose motors were on before the start and carry it (the caller
    // read that from them): switched off, the arm would fall.
    bool keep_on_after_failed_start = false;
    // The motors switch themselves off when no command comes for a set time (their CAN
    // timeout). A start whose first command would come later than this many ms after the
    // first motor was switched on is refused. 0: these motors have no such timeout.
    int max_start_gap_ms = 0;
    // A start is refused when a joint stands further than this (rad) outside its range
    // (joint_pos_limits), before the loop thread starts. Negative: no such check.
    double start_limit_slack = -1.0;
    // For a bus whose adapter jams when frames get no answer (a CAN adapter whose arm has
    // no power: every frame waits in it for an acknowledgement that never comes, and after
    // about 20 it takes nothing more until it is plugged in again). The loop never has more
    // than this many frames out without any reply, at start, while it runs and at stop. A
    // start sends one frame first and is refused when it gets no answer. A running loop
    // that hears nothing sends single frames to listen, then nothing more until the next
    // start, and the stop sends nothing into a bus that was silent at the end.
    // 0: no limit (a serial board takes any number of frames). Else at least 9: a cycle
    // sends seven frames, eight when it writes the gripper's control mode.
    int unanswered_frame_limit = 0;
    // A start is refused when the model cannot be loaded, also when model_path names none.
    // False: the loop warns and runs without gravity torques.
    bool require_gravity_model = false;
    // gripper_open_pos: offset from the calibrated zero (hard stop) in the
    // close direction.  A small negative value backs off from the hard stop
    // so the gripper rests force-free when commanded fully open.
    double gripper_open_pos = 0.0;
    double gripper_closed_pos = -4.7;
    double max_gripper_torque_nm = 1.0;
    // Strong grip (strong_grip.h). strong_gripper_torque_nm > 0 = on: the
    // gripper current limit is that value (<= 3 Nm), gripper commands are
    // accepted up to 1.10, and the reported position is not clamped at 1.0.
    double strong_gripper_torque_nm = 0.0;
    double torque_constant = 0.945;
    double emit_velocity_scale = 100.0;
    double emit_current_scale = 1000.0;
    double gripper_cal_timeout_s = 10.0;  // wall-clock timeout for calibration

    // Slew rate limiting (max position change per cycle in radians)
    // At 250 Hz, 0.01 rad/cycle = 2.5 rad/s max slew rate.
    // Set to 0.0 to disable rate limiting for a joint.
    std::array<double, 6> max_pos_delta_per_cycle = {0.02, 0.02, 0.02, 0.06, 0.06, 0.06};

    // Acceleration guard on the slew ramp (rad/cycle²): caps how fast the
    // per-cycle step may GROW, so a discontinuous position command ramps up
    // smoothly instead of demanding the full slew rate in one cycle (the
    // torque transient of that commanded-velocity step is what browns out
    // the supply when a policy jumps from rest). Shrinking toward the target
    // is never limited (no overshoot) — see slew.h. 0.0 disables (default).
    std::array<double, 6> max_accel_per_cycle2 = {};

    // Communication loss detection
    int max_consecutive_empty_cycles = 50;  // 50 cycles = 200ms at 250Hz
    // TX side of the same watchdog. A frame write that cannot complete within
    // tx_frame_timeout_us fails (and the cycle skips its remaining frames); this
    // many consecutive cycles with a failed write latch comm loss (tx_stalled).
    // 500 us: a healthy write only copies 30 bytes into the kernel/URB queue
    // (microseconds), so waiting longer buys nothing - and even a stalled cycle
    // then costs at most 0.5 ms of its 4 ms budget.
    int tx_frame_timeout_us = 500;
    int max_consecutive_tx_fail_cycles = 50;  // 200 ms at 250 Hz, like the RX side
    CommLossAction comm_loss_action = CommLossAction::DISABLE;
    // With DISABLE: the switch-off frames are sent once when comm loss begins. 0: once,
    // whether the adapter took them or not. More: when the adapter refused one, they are
    // sent again in the next cycle, this many times at most.
    int comm_loss_disable_retries = 0;
    int per_motor_stale_threshold = 100;    // flag motor after 100 cycles (~400ms)

    // Shutdown
    bool disable_torque_on_disconnect = true;

    // Per-cycle telemetry (telemetry.h): off = no ring, one null check per cycle.
    // On, every control cycle is kept in a ring of telemetry_ring_size slots
    // (1024 = about 4 s at 250 Hz) for read_telemetry() to drain.
    bool telemetry = false;
    int telemetry_ring_size = 1024;

    // RT
    int rt_priority = 80;
    int rt_cpu_affinity = -1;
    bool rt_use_mlockall = true;
};

struct JointState {
    std::array<double, 6> pos = {};
    std::array<double, 6> vel = {};
    std::array<double, 6> torque = {};
};

struct GripperState {
    double pos = 0.0;
    double torque = 0.0;
    double vel = 0.0;
};

// Timestamped state snapshot used by get_state_at() for timestamp-aligned
// observation assembly. ts_mono_ns is the CLOCK_MONOTONIC time at which the
// RT thread observed and published this state (same time base the camera
// daemon uses for its frame timestamps).
struct TimedJointSnapshot {
    uint64_t ts_mono_ns = 0;
    JointState joints;
    GripperState gripper;
};

struct HealthState {
    // Safety
    bool damping_mode = false;
    int overcurrent_count = 0;
    int overspeed_count = 0;

    // Communication
    bool comm_loss = false;
    int consecutive_empty_cycles = 0;
    uint64_t total_rx_bytes = 0;
    uint64_t total_tx_frames = 0;
    uint64_t total_write_errors = 0;
    std::array<uint64_t, 7> motor_last_seen_cycle = {};
    std::array<bool, 7> motor_stale = {};
    // The state code of each motor's last reply (dm_protocol.h decode_motor_status:
    // 0 off, 1 on, 8 over-voltage, 9 under-voltage, 0xA over-current, 0xB and 0xC
    // over-temperature, 0xD communication lost, 0xE overload).
    std::array<uint8_t, 7> motor_state_code = {};
    // TX watchdog: the adapter stopped taking frames (comm_loss is latched too).
    bool tx_stalled = false;
    int consecutive_tx_fail_cycles = 0;
    // Command reads that stayed torn for a whole cycle (the last good command
    // was reused). Diagnostic only.
    uint64_t torn_command_reads = 0;

    // Loop metadata
    uint64_t loop_count = 0;
};

class RtControlLoop {
public:
    explicit RtControlLoop(const RtLoopConfig& cfg);
    // With the bus to use instead of the one cfg.transport names (tests: a fake bus).
    RtControlLoop(const RtLoopConfig& cfg, std::unique_ptr<MotorBus> bus);
    ~RtControlLoop();

    RtControlLoop(const RtControlLoop&) = delete;
    RtControlLoop& operator=(const RtControlLoop&) = delete;

    void start();
    // Stop the RT thread and close the port. Always returns within about
    // timeout_ms (+ the port close deadline): false = the thread did not exit in
    // time and was abandoned (detached, port left open) - the caller must keep
    // this object alive, since the thread still references it.
    bool stop(int timeout_ms = 2000);
    // ms from switching the first motor on to the loop's first commands. -1 before, and
    // for an arm without max_start_gap_ms, whose start is not timed.
    double start_gap_ms() const {
        const uint64_t ready = loop_ready_ns_.load(std::memory_order_acquire);
        return (ready == 0 || first_on_ns_ == 0) ? -1.0 : static_cast<double>(ready - first_on_ns_) / 1e6;
    }

    // Commands (lock-free writes via seqlock)
    void command_joint_pos(const double* q6);
    void command_gripper(double normalized);  // 0=open, 1=closed

    // State (lock-free reads, always whole: latest.h)
    JointState get_joint_state() const;
    GripperState get_gripper_state() const;
    // The gripper motor itself: position in rad, speed in rad/s, torque in Nm.
    GripperState get_gripper_motor_state() const;

    // The gripper's travel as motor positions (rad): where command 0 (open) and
    // command 1 (closed) are. For a gripper whose stops the caller finds.
    void set_gripper_range(double open_pos, double closed_pos);
    // What the gripper motor gets from the next cycle on. The loop writes the
    // control mode this needs into the motor's memory (4 for POSITION, 1 otherwise)
    // when it changes.
    void set_gripper_drive(GripperDrive drive);
    GripperDrive gripper_drive() const {
        return static_cast<GripperDrive>(gripper_drive_.load(std::memory_order_acquire));
    }
    // The MIT command of GripperDrive::MIT: torque = kp (q - pos) + kd (dq - vel) + tau.
    // Not refreshed for command_timeout_s, the gripper rests.
    void command_gripper_mit(double kp, double kd, double q, double dq, double tau);
    // The control mode the gripper motor last acknowledged, -1 = none yet.
    int gripper_ctrl_mode() const { return gripper_mode_acked_.load(std::memory_order_acquire); }

    // Timestamp-aligned state lookup. Returns the latest snapshot whose
    // ts_mono_ns <= the requested time, sourced from a small ring of recent
    // RT-thread publications. Returns true on success; false if no sample
    // at-or-before `ts_ns` is available (target time predates the oldest
    // still-buffered slot, or no samples have been published yet).
    //
    // Used by timestamp-aligned observation assembly: the record /
    // rollout loop picks the latest camera frame's kernel capture timestamp
    // as the reference T and asks every other sensor for its state at T.
    bool get_state_at(uint64_t ts_ns, TimedJointSnapshot& out) const;

    // Health and error state (lock-free read, always whole: latest.h). From start() to the
    // first cycle it is empty: loop_count is 0. A state code of 0 means "off" only once that
    // motor has answered, which takes some cycles of the warm-up.
    HealthState get_health() const;

    // Reset safety errors (damping mode, overcurrent, overspeed, comm loss).
    // Blocks until the RT thread processes the reset, with a timeout.
    // Throws std::runtime_error if not acknowledged within timeout_ms.
    // Pass timeout_ms=0 for fire-and-forget (non-blocking).
    void reset_errors(int timeout_ms = 100);

    // Runtime toggle for the acceleration guard on the slew ramp (step 7).
    // Off ⇒ slew_step() sees max_accel = 0.0 (its documented disable path);
    // the slew-rate cap itself stays active. Lets the DAgger strategy bypass
    // the guard while a human intervenes (leader teleop is continuous, so the
    // guard only adds lag there) and restore it before handing back to the
    // policy. Default on.
    void set_accel_guard(bool on) {
        accel_guard_enabled_.store(on, std::memory_order_relaxed);
    }
    bool accel_guard_enabled() const {
        return accel_guard_enabled_.load(std::memory_order_relaxed);
    }

    // Runtime choice of whether stop() releases (disables) the motors.
    // Seeded from RtLoopConfig::disable_torque_on_disconnect. The session
    // layer arms it only once the arm is verifiably parked at its rest pose
    // (a released arm that isn't parked falls), so a crash or abort
    // mid-session keeps the config default and the motors hold position.
    void set_disable_torque_on_disconnect(bool on) {
        disable_torque_on_disconnect_.store(on, std::memory_order_relaxed);
    }
    bool disable_torque_on_disconnect() const {
        return disable_torque_on_disconnect_.load(std::memory_order_relaxed);
    }

    // Telemetry (RtLoopConfig::telemetry). read_telemetry() copies up to `max`
    // slots from index `from` on and returns how many; see TelemetryRing::read.
    // Without telemetry it returns 0 and leaves next = from, dropped = 0.
    bool telemetry_enabled() const { return telem_ != nullptr; }
    size_t telemetry_capacity() const { return telem_ ? telem_->capacity() : 0; }
    // Slots published so far (0 without telemetry).
    uint64_t telemetry_write_index() const { return telem_ ? telem_->write_index() : 0; }
    size_t read_telemetry(uint64_t from, TelemetrySlot* out, size_t max,
                          uint64_t& next, uint64_t& dropped) const;

    // Diagnostics
    PerfSnapshot get_perf() const;
    size_t read_cycle_times(float* buf, size_t max) const;
    void reset_perf(int timeout_ms = 100);
    bool is_running() const { return running_.load(std::memory_order_acquire); }
    bool is_rt_active() const { return rt_active_; }

private:
    void configure_motors();
    void calibrate_gripper();
    void read_gripper_start_state();
    // Write the gripper motor's control mode (its memory, not its flash), up to three
    // times. True once the motor acknowledged it. Not for the RT thread.
    bool write_gripper_mode(uint8_t mode);
    MotorLimits limits(size_t motor) const { return limits_of(cfg_.motors[motor]); }
    void rt_thread_func();

    // Seqlock helpers
    struct CommandBuffer {
        std::array<double, 6> q_des = {};
        double gripper_des = 0.0;
        uint64_t timestamp_ns = 0;
    };

    struct StateBuffer {
        std::array<double, 7> pos = {};
        std::array<double, 7> vel = {};
        std::array<double, 7> torque = {};
    };

    RtLoopConfig cfg_;
    std::unique_ptr<MotorBus> bus_;
    GravityCompensator grav_comp_;
    PacketParser parser_;
    PerfCounters perf_;
    SafetyState safety_state_;

    // Command seqlock (Python writes, RT reads)
    alignas(64) CommandBuffer cmd_buf_;
    alignas(64) std::atomic<uint64_t> cmd_seq_{0};

    // What start() reads of the motors, the RT thread's first state.
    StateBuffer state_buf_;
    // The newest state (RT writes, Python reads)
    Latest<StateBuffer> state_;

    // Timestamped state ring (RT writes, Python reads via get_state_at).
    // 256 slots at 250 Hz ≈ 1 s of history — plenty of margin for aligning
    // observations to camera frames that are 5–30 ms older than the tick.
    static constexpr size_t STATE_RING_SIZE = 256;
    struct RingSlot {
        uint64_t ts_mono_ns;
        std::array<double, 7> pos;     // 6 joints + gripper
        std::array<double, 7> vel;
        std::array<double, 7> torque;
    };
    alignas(64) std::array<RingSlot, STATE_RING_SIZE> state_ring_;
    alignas(64) std::atomic<uint64_t> state_ring_write_idx_{0};

    // The newest health (RT writes, Python reads)
    Latest<HealthState> health_;

    // RT-thread-only mutable health tracking
    HealthState health_rt_;

    // Error reset coordination (Python sets, RT thread increments ack after processing)
    std::atomic<bool> error_reset_requested_{false};
    std::atomic<uint64_t> error_reset_ack_{0};

    // Acceleration-guard toggle (Python writes, RT reads each cycle)
    std::atomic<bool> accel_guard_enabled_{true};

    // Release-on-stop toggle (Python writes; stop() reads it after the RT
    // thread has joined). Seeded from cfg_.disable_torque_on_disconnect.
    std::atomic<bool> disable_torque_on_disconnect_{true};

    // One frame out, bounded by cfg_.tx_frame_timeout_us (RT thread only). Once a
    // write fails in a cycle the rest of that cycle's frames are skipped.
    bool send_frame(const uint8_t* frame, bool& cycle_tx_failed);
    // "[left cycle 12]" / "[cycle 12]" (label empty) - RT-thread log prefix.
    const char* cycle_tag(uint64_t loop_count);
    char tag_buf_[64] = {};
    // "[left] " (or "") - prefix for the loop's non-cycle log lines.
    std::string arm_prefix_;

    std::atomic<bool> running_{false};
    // Set by the RT thread as its very last action; stop() waits on it with a
    // deadline instead of an unbounded join().
    std::atomic<bool> thread_exited_{true};
    bool thread_abandoned_ = false;
    std::thread thread_;
    bool rt_active_ = false;

    // Per-cycle telemetry ring, only when cfg_.telemetry (else null).
    std::unique_ptr<TelemetryRing> telem_;

    // Gripper MIT command (Python writes, RT reads), for GripperDrive::MIT.
    struct GripperMitCommand {
        double kp = 0.0, kd = 0.0, q = 0.0, dq = 0.0, tau = 0.0;
        uint64_t timestamp_ns = 0;
    };
    alignas(64) GripperMitCommand gmit_buf_;
    alignas(64) std::atomic<uint64_t> gmit_seq_{0};
    std::atomic<int> gripper_drive_{static_cast<int>(GripperDrive::POSITION)};
    std::atomic<int> gripper_mode_acked_{-1};
    // The control mode this loop last wrote into the gripper motor (0 = none). Set in
    // start(), then by the RT thread, read by stop() after the thread has ended.
    std::atomic<int> gripper_mode_written_{0};
    // Start timing: when the first motor was switched on, and when the loop thread began
    // its first cycle that sends commands (0: not yet).
    uint64_t first_on_ns_ = 0;
    std::atomic<uint64_t> loop_ready_ns_{0};
    void refuse_late_start(double gap_ms, bool bus_open);
    // One frame out and the wait for its reply, outside the RT thread. With
    // cfg_.unanswered_frame_limit it counts frames without a reply, and once the limit is
    // reached it sends nothing more.
    size_t exchange(const uint8_t* tx, uint8_t* rx_buf, size_t rx_max, int timeout_us = 2000,
                    bool switch_off = false);
    // Frames sent since a reply last came (only counted with cfg_.unanswered_frame_limit).
    // start() counts it, then the RT thread, then stop() reads it after the thread ended.
    int unanswered_ = 0;
    // Per motor, the frames sent since the last one to it (RT thread only).
    std::array<int, 7> frames_since_ = {};
    // Set by the RT thread as it ends: it heard nothing for its last cycles, so stop()
    // sends nothing more into that bus (cfg_.unanswered_frame_limit).
    bool bus_silent_ = false;
    // Whether a packet under a motor's own id (slave id) counts as its reply. On a serial
    // board, as always. Not on a CAN interface, where such a frame is another program's
    // command to the motor, never the motor's answer.
    bool reply_by_slave_id_ = true;

    // Whole turns taken off each motor's reading (cfg_.wrap_start_position), fixed
    // before the RT thread starts. All zero otherwise.
    std::array<double, 7> pos_offset_ = {};

    // Where the gripper is open and closed, as motor positions. The open one is the
    // calibration result, or both come from set_gripper_range.
    std::atomic<double> gripper_open_pos_{0.0};
    std::atomic<double> gripper_closed_pos_{0.0};
    // Upper bound of the REPORTED normalized gripper position. 1.0 as always;
    // with strong grip on (strong_grip.h) the gripper closes past 1.0 and the
    // real reading is reported unclamped above (lower bound stays 0).
    double gripper_obs_max_ = 1.0;
    // Upper clamp of gripper commands: 1.0, or 1.10 with strong grip on.
    double gripper_cmd_max_ = 1.0;

    // Slew rate limiter state (RT thread only)
    std::array<double, 6> slew_target_ = {};
    // Last cycle's slew step (rad/cycle) — the acceleration guard's memory.
    // Reset to 0 wherever slew_target_ snaps to the current position.
    std::array<double, 6> slew_step_prev_ = {};
};

} // namespace trlc
