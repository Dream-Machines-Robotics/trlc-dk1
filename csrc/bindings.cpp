#include <algorithm>

#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#include <nanobind/stl/array.h>
#include <nanobind/ndarray.h>

#include "control_loop.h"
#include "rt_utils.h"

namespace nb = nanobind;
using namespace trlc;

NB_MODULE(_trlc_dk1_rt, m) {
    m.doc() = "TRLC-DK1 real-time control loop (C++ with nanobind)";
    // The version of what this extension and trlc_dk1_control/rt_robot.py agree on. The
    // Python side refuses to start on another number: raise both together (LOOP_API there).
    m.attr("LOOP_API") = 2;

    // MotorType enum
    nb::enum_<MotorType>(m, "MotorType")
        .value("DM4310", MotorType::DM4310)
        .value("DM4310_48V", MotorType::DM4310_48V)
        .value("DM4340", MotorType::DM4340)
        .value("DM4340_48V", MotorType::DM4340_48V)
        .value("DM6006", MotorType::DM6006)
        .value("DM8006", MotorType::DM8006)
        .value("DM8009", MotorType::DM8009)
        .value("DM10010L", MotorType::DM10010L)
        .value("DM10010", MotorType::DM10010)
        .value("DMH3510", MotorType::DMH3510)
        .value("DMH6215", MotorType::DMH6215)
        .value("DMG6220", MotorType::DMG6220);

    // CommLossAction enum
    nb::enum_<CommLossAction>(m, "CommLossAction")
        .value("HOLD", CommLossAction::HOLD)
        .value("DISABLE", CommLossAction::DISABLE);

    // MotorDescriptor
    nb::class_<MotorDescriptor>(m, "MotorDescriptor")
        .def(nb::init<>())
        .def_rw("name", &MotorDescriptor::name)
        .def_rw("type", &MotorDescriptor::type)
        .def_rw("slave_id", &MotorDescriptor::slave_id)
        .def_rw("master_id", &MotorDescriptor::master_id)
        .def_rw("q_max", &MotorDescriptor::q_max)
        .def_rw("dq_max", &MotorDescriptor::dq_max)
        .def_rw("tau_max", &MotorDescriptor::tau_max);

    // GripperDrive enum
    nb::enum_<GripperDrive>(m, "GripperDrive")
        .value("POSITION", GripperDrive::POSITION)
        .value("REST", GripperDrive::REST)
        .value("MIT", GripperDrive::MIT);

    // PerfSnapshot
    nb::class_<PerfSnapshot>(m, "PerfSnapshot")
        .def(nb::init<>())
        .def_ro("loop_count", &PerfSnapshot::loop_count)
        .def_ro("min_cycle_us", &PerfSnapshot::min_cycle_us)
        .def_ro("max_cycle_us", &PerfSnapshot::max_cycle_us)
        .def_ro("mean_cycle_us", &PerfSnapshot::mean_cycle_us)
        .def_ro("deadline_misses", &PerfSnapshot::deadline_misses)
        .def_prop_ro("histogram", [](const PerfSnapshot& s) {
            return nb::ndarray<nb::numpy, const uint64_t, nb::shape<6>>(
                s.histogram.data(), {6});
        });

    // RtLoopConfig
    nb::class_<RtLoopConfig>(m, "RtLoopConfig")
        .def(nb::init<>())
        .def_rw("serial_port", &RtLoopConfig::serial_port)
        .def_rw("transport", &RtLoopConfig::transport)
        .def_rw("open_settle_ms", &RtLoopConfig::open_settle_ms)
        .def_rw("write_joint_mode_on_start", &RtLoopConfig::write_joint_mode_on_start)
        .def_rw("clear_errors_on_start", &RtLoopConfig::clear_errors_on_start)
        .def_rw("wrap_start_position", &RtLoopConfig::wrap_start_position)
        .def_rw("gripper_home_at_start", &RtLoopConfig::gripper_home_at_start)
        .def_rw("gripper_mode_on_stop", &RtLoopConfig::gripper_mode_on_stop)
        .def_rw("gripper_mit_at_start", &RtLoopConfig::gripper_mit_at_start)
        .def_rw("keep_on_after_failed_start", &RtLoopConfig::keep_on_after_failed_start)
        .def_rw("max_start_gap_ms", &RtLoopConfig::max_start_gap_ms)
        .def_rw("start_limit_slack", &RtLoopConfig::start_limit_slack)
        .def_rw("unanswered_frame_limit", &RtLoopConfig::unanswered_frame_limit)
        .def_rw("require_gravity_model", &RtLoopConfig::require_gravity_model)
        .def_rw("comm_loss_disable_retries", &RtLoopConfig::comm_loss_disable_retries)
        .def_rw("resume_from_last_sent", &RtLoopConfig::resume_from_last_sent)
        .def_prop_rw("gravity_comp_joint_scale",
            [](const RtLoopConfig& c) {
                return nb::ndarray<nb::numpy, const double, nb::shape<6>>(
                    c.gravity_comp_joint_scale.data(), {6});
            },
            [](RtLoopConfig& c, nb::ndarray<nb::numpy, const double, nb::shape<6>> arr) {
                const double* p = arr.data();
                for (int i = 0; i < 6; ++i) c.gravity_comp_joint_scale[static_cast<size_t>(i)] = p[i];
            })
        .def_rw("label", &RtLoopConfig::label)
        .def_rw("tx_frame_timeout_us", &RtLoopConfig::tx_frame_timeout_us)
        .def_rw("max_consecutive_tx_fail_cycles", &RtLoopConfig::max_consecutive_tx_fail_cycles)
        .def_rw("loop_hz", &RtLoopConfig::loop_hz)
        .def_rw("motors", &RtLoopConfig::motors)
        .def_rw("limit_buffer", &RtLoopConfig::limit_buffer)
        .def_rw("model_path", &RtLoopConfig::model_path)
        .def_rw("gravity_comp_scale", &RtLoopConfig::gravity_comp_scale)
        .def_rw("command_timeout_s", &RtLoopConfig::command_timeout_s)
        .def_rw("overcurrent_threshold", &RtLoopConfig::overcurrent_threshold)
        .def_rw("overspeed_threshold", &RtLoopConfig::overspeed_threshold)
        .def_rw("min_motors_required", &RtLoopConfig::min_motors_required)
        .def_rw("gripper_open_pos", &RtLoopConfig::gripper_open_pos)
        .def_rw("gripper_closed_pos", &RtLoopConfig::gripper_closed_pos)
        .def_rw("max_gripper_torque_nm", &RtLoopConfig::max_gripper_torque_nm)
        .def_rw("strong_gripper_torque_nm", &RtLoopConfig::strong_gripper_torque_nm)
        .def_rw("torque_constant", &RtLoopConfig::torque_constant)
        .def_rw("emit_velocity_scale", &RtLoopConfig::emit_velocity_scale)
        .def_rw("emit_current_scale", &RtLoopConfig::emit_current_scale)
        .def_rw("gripper_cal_timeout_s", &RtLoopConfig::gripper_cal_timeout_s)
        .def_rw("disable_torque_on_disconnect", &RtLoopConfig::disable_torque_on_disconnect)
        .def_rw("telemetry", &RtLoopConfig::telemetry)
        .def_rw("telemetry_ring_size", &RtLoopConfig::telemetry_ring_size)
        .def_rw("rt_priority", &RtLoopConfig::rt_priority)
        .def_rw("rt_cpu_affinity", &RtLoopConfig::rt_cpu_affinity)
        .def_rw("rt_use_mlockall", &RtLoopConfig::rt_use_mlockall)
        .def_rw("max_consecutive_empty_cycles", &RtLoopConfig::max_consecutive_empty_cycles)
        .def_rw("comm_loss_action", &RtLoopConfig::comm_loss_action)
        .def_rw("per_motor_stale_threshold", &RtLoopConfig::per_motor_stale_threshold)
        // std::array properties exposed via lambdas for numpy compatibility
        .def_prop_rw("default_kp",
            [](const RtLoopConfig& c) {
                return nb::ndarray<nb::numpy, const double, nb::shape<6>>(
                    c.default_kp.data(), {6});
            },
            [](RtLoopConfig& c, nb::ndarray<nb::numpy, const double, nb::shape<6>> arr) {
                const double* p = arr.data();
                for (int i = 0; i < 6; ++i) c.default_kp[static_cast<size_t>(i)] = p[i];
            })
        .def_prop_rw("default_kd",
            [](const RtLoopConfig& c) {
                return nb::ndarray<nb::numpy, const double, nb::shape<6>>(
                    c.default_kd.data(), {6});
            },
            [](RtLoopConfig& c, nb::ndarray<nb::numpy, const double, nb::shape<6>> arr) {
                const double* p = arr.data();
                for (int i = 0; i < 6; ++i) c.default_kd[static_cast<size_t>(i)] = p[i];
            })
        .def_prop_rw("joint_pos_limits",
            [](const RtLoopConfig& c) {
                return nb::ndarray<nb::numpy, const double, nb::shape<12>>(
                    c.joint_pos_limits.data(), {12});
            },
            [](RtLoopConfig& c, nb::ndarray<nb::numpy, const double, nb::shape<12>> arr) {
                const double* p = arr.data();
                for (int i = 0; i < 12; ++i) c.joint_pos_limits[static_cast<size_t>(i)] = p[i];
            })
        .def_prop_rw("joint_torque_limits",
            [](const RtLoopConfig& c) {
                return nb::ndarray<nb::numpy, const double, nb::shape<6>>(
                    c.joint_torque_limits.data(), {6});
            },
            [](RtLoopConfig& c, nb::ndarray<nb::numpy, const double, nb::shape<6>> arr) {
                const double* p = arr.data();
                for (int i = 0; i < 6; ++i) c.joint_torque_limits[static_cast<size_t>(i)] = p[i];
            })
        .def_prop_rw("joint_velocity_limits",
            [](const RtLoopConfig& c) {
                return nb::ndarray<nb::numpy, const double, nb::shape<6>>(
                    c.joint_velocity_limits.data(), {6});
            },
            [](RtLoopConfig& c, nb::ndarray<nb::numpy, const double, nb::shape<6>> arr) {
                const double* p = arr.data();
                for (int i = 0; i < 6; ++i) c.joint_velocity_limits[static_cast<size_t>(i)] = p[i];
            })
        .def_prop_rw("max_pos_delta_per_cycle",
            [](const RtLoopConfig& c) {
                return nb::ndarray<nb::numpy, const double, nb::shape<6>>(
                    c.max_pos_delta_per_cycle.data(), {6});
            },
            [](RtLoopConfig& c, nb::ndarray<nb::numpy, const double, nb::shape<6>> arr) {
                const double* p = arr.data();
                for (int i = 0; i < 6; ++i) c.max_pos_delta_per_cycle[static_cast<size_t>(i)] = p[i];
            })
        .def_prop_rw("max_accel_per_cycle2",
            [](const RtLoopConfig& c) {
                return nb::ndarray<nb::numpy, const double, nb::shape<6>>(
                    c.max_accel_per_cycle2.data(), {6});
            },
            [](RtLoopConfig& c, nb::ndarray<nb::numpy, const double, nb::shape<6>> arr) {
                const double* p = arr.data();
                for (int i = 0; i < 6; ++i) c.max_accel_per_cycle2[static_cast<size_t>(i)] = p[i];
            });

    // JointState
    nb::class_<JointState>(m, "JointState")
        .def_prop_ro("pos", [](const JointState& s) {
            return nb::ndarray<nb::numpy, const double, nb::shape<6>>(s.pos.data(), {6});
        })
        .def_prop_ro("vel", [](const JointState& s) {
            return nb::ndarray<nb::numpy, const double, nb::shape<6>>(s.vel.data(), {6});
        })
        .def_prop_ro("torque", [](const JointState& s) {
            return nb::ndarray<nb::numpy, const double, nb::shape<6>>(s.torque.data(), {6});
        });

    // GripperState
    nb::class_<GripperState>(m, "GripperState")
        .def_ro("pos", &GripperState::pos)
        .def_ro("torque", &GripperState::torque)
        .def_ro("vel", &GripperState::vel);

    // TimedJointSnapshot — returned by get_state_at() for time-aligned reads.
    nb::class_<TimedJointSnapshot>(m, "TimedJointSnapshot")
        .def_ro("ts_mono_ns", &TimedJointSnapshot::ts_mono_ns)
        .def_ro("joints", &TimedJointSnapshot::joints)
        .def_ro("gripper", &TimedJointSnapshot::gripper);

    // HealthState
    nb::class_<HealthState>(m, "HealthState")
        .def(nb::init<>())
        .def_ro("damping_mode", &HealthState::damping_mode)
        .def_ro("overcurrent_count", &HealthState::overcurrent_count)
        .def_ro("overspeed_count", &HealthState::overspeed_count)
        .def_ro("comm_loss", &HealthState::comm_loss)
        .def_ro("consecutive_empty_cycles", &HealthState::consecutive_empty_cycles)
        .def_ro("total_rx_bytes", &HealthState::total_rx_bytes)
        .def_ro("total_tx_frames", &HealthState::total_tx_frames)
        .def_ro("total_write_errors", &HealthState::total_write_errors)
        .def_ro("loop_count", &HealthState::loop_count)
        .def_ro("tx_stalled", &HealthState::tx_stalled)
        .def_ro("consecutive_tx_fail_cycles", &HealthState::consecutive_tx_fail_cycles)
        .def_ro("torn_command_reads", &HealthState::torn_command_reads)
        .def_prop_ro("motor_last_seen_cycle", [](const HealthState& h) {
            return nb::ndarray<nb::numpy, const uint64_t, nb::shape<7>>(
                h.motor_last_seen_cycle.data(), {7});
        })
        .def_prop_ro("motor_stale", [](const HealthState& h) {
            nb::list result;
            for (int i = 0; i < 7; ++i) result.append(h.motor_stale[i]);
            return result;
        })
        .def_prop_ro("motor_state_code", [](const HealthState& h) {
            nb::list result;
            for (int i = 0; i < 7; ++i) result.append(static_cast<int>(h.motor_state_code[i]));
            return result;
        });

    // RtControlLoop
    nb::class_<RtControlLoop>(m, "RtControlLoop")
        .def(nb::init<const RtLoopConfig&>())
        // start/stop/reset_* wait (motor setup, thread exit, RT-thread acks) and touch
        // no Python objects: release the GIL so a slow or wedged arm can never freeze
        // the interpreter - other threads and signal handlers keep running.
        .def("start", &RtControlLoop::start, nb::call_guard<nb::gil_scoped_release>())
        .def("stop", &RtControlLoop::stop, nb::arg("timeout_ms") = 2000,
             nb::call_guard<nb::gil_scoped_release>(),
             "Stop the RT thread and close the port; returns within ~timeout_ms. False = "
             "the thread did not exit and was abandoned - keep this object alive.")
        .def("command_joint_pos", [](RtControlLoop& loop,
                nb::ndarray<nb::numpy, const double, nb::shape<6>> q) {
            loop.command_joint_pos(q.data());
        })
        .def("command_gripper", &RtControlLoop::command_gripper)
        .def("get_joint_state", &RtControlLoop::get_joint_state)
        .def("get_gripper_state", &RtControlLoop::get_gripper_state)
        .def("get_gripper_motor_state", &RtControlLoop::get_gripper_motor_state)
        .def("set_gripper_range", &RtControlLoop::set_gripper_range, nb::arg("open_pos"), nb::arg("closed_pos"),
             "Where gripper command 0 (open) and 1 (closed) are, as motor positions in rad.")
        .def("set_gripper_drive", &RtControlLoop::set_gripper_drive, nb::arg("drive"),
             "What the gripper motor gets from the next cycle on (GripperDrive).")
        .def("gripper_drive", &RtControlLoop::gripper_drive)
        .def("command_gripper_mit", &RtControlLoop::command_gripper_mit,
             nb::arg("kp"), nb::arg("kd"), nb::arg("q"), nb::arg("dq"), nb::arg("tau"),
             "The MIT command of GripperDrive.MIT. Not refreshed for command_timeout_s, the gripper rests.")
        .def("gripper_ctrl_mode", &RtControlLoop::gripper_ctrl_mode,
             "The control mode the gripper motor last acknowledged, -1 = none yet.")
        .def("get_state_at",
             [](const RtControlLoop& loop, uint64_t ts_ns) -> nb::object {
                 TimedJointSnapshot snap;
                 if (!loop.get_state_at(ts_ns, snap)) {
                     return nb::none();
                 }
                 return nb::cast(snap);
             },
             nb::arg("ts_ns"),
             "Return a TimedJointSnapshot (joints + gripper) whose ts_mono_ns "
             "is the latest sample at-or-before the requested time; None if no "
             "such sample is available in the ~1s ring of recent state.")
        .def("get_health", &RtControlLoop::get_health)
        .def("start_gap_ms", &RtControlLoop::start_gap_ms)
        .def("reset_errors", &RtControlLoop::reset_errors, nb::arg("timeout_ms") = 100,
             nb::call_guard<nb::gil_scoped_release>())
        .def("set_accel_guard", &RtControlLoop::set_accel_guard, nb::arg("on"),
             "Enable/disable the acceleration guard on the slew ramp at runtime "
             "(off = slew_step sees max_accel 0.0; the slew-rate cap stays active).")
        .def("accel_guard_enabled", &RtControlLoop::accel_guard_enabled)
        .def("set_disable_torque_on_disconnect",
             &RtControlLoop::set_disable_torque_on_disconnect, nb::arg("on"),
             "Choose at runtime whether stop() releases (disables) the motors. Seeded "
             "from RtLoopConfig.disable_torque_on_disconnect; arm it only once the arm "
             "is parked at its rest pose - a released arm that isn't parked falls.")
        .def("disable_torque_on_disconnect", &RtControlLoop::disable_torque_on_disconnect)
        .def("get_perf", &RtControlLoop::get_perf)
        .def("read_cycle_times", [](const RtControlLoop& loop, size_t max_count) {
            std::vector<float> buf(max_count);
            size_t n = loop.read_cycle_times(buf.data(), max_count);
            buf.resize(n);
            // Return as numpy array
            auto* data = new float[n];
            std::copy(buf.begin(), buf.end(), data);
            nb::capsule owner(data, [](void* p) noexcept { delete[] static_cast<float*>(p); });
            return nb::ndarray<nb::numpy, float>(data, {n}, owner);
        })
        .def("reset_perf", &RtControlLoop::reset_perf, nb::arg("timeout_ms") = 100,
             nb::call_guard<nb::gil_scoped_release>())
        .def("telemetry_enabled", &RtControlLoop::telemetry_enabled)
        .def("telemetry_capacity", &RtControlLoop::telemetry_capacity)
        // Telemetry slots from index `from_idx` on, as raw bytes: a (n, slot_size)
        // uint8 array to view with the dtype built from telemetry_fields(), plus the
        // index to ask for next and how many slots were lost before `from_idx` got
        // read. The copy runs without the GIL.
        .def("read_telemetry", [](const RtControlLoop& loop, uint64_t from_idx, size_t max_count) {
            // Room for what is there now (plus a little that may land meanwhile), not
            // for max_count: a drain ten times a second usually finds about 25 slots.
            const uint64_t w = loop.telemetry_write_index();
            const uint64_t avail = w > from_idx ? w - from_idx : 0;
            max_count = static_cast<size_t>(std::min<uint64_t>(
                {static_cast<uint64_t>(std::min<size_t>(max_count, 65536)), avail + 64,
                 static_cast<uint64_t>(loop.telemetry_capacity())}));
            auto* data = new TelemetrySlot[max_count > 0 ? max_count : 1];
            uint64_t next = from_idx, dropped = 0;
            size_t n = 0;
            {
                nb::gil_scoped_release release;
                n = loop.read_telemetry(from_idx, data, max_count, next, dropped);
            }
            nb::capsule owner(data, [](void* p) noexcept { delete[] static_cast<TelemetrySlot*>(p); });
            auto arr = nb::ndarray<nb::numpy, uint8_t>(
                reinterpret_cast<uint8_t*>(data), {n, sizeof(TelemetrySlot)}, owner);
            return nb::make_tuple(arr, next, dropped);
        }, nb::arg("from_idx"), nb::arg("max_count") = 4096)
        .def("is_running", &RtControlLoop::is_running)
        .def("is_rt_active", &RtControlLoop::is_rt_active);

    // Telemetry slot layout: (name, offset, kind, itemsize, count) per field.
    m.def("telemetry_fields", []() {
        nb::list out;
        for (const auto& f : telemetry_fields()) {
            out.append(nb::make_tuple(std::string(f.name), f.offset, std::string(1, f.kind), f.itemsize, f.count));
        }
        return out;
    });
    m.def("telemetry_slot_size", []() { return sizeof(TelemetrySlot); });

    // Free functions
    m.def("detect_rt_kernel", &detect_rt_kernel,
          "Check if running on a PREEMPT_RT kernel");
}
