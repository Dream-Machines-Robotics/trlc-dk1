"""
DK1RobotRT — Drop-in replacement for DK1Robot using the C++ RT control loop.

Uses the _trlc_dk1_rt nanobind extension for a single-threaded 250 Hz
control loop with optional PREEMPT_RT support and lock-free communication.
"""

from __future__ import annotations

import importlib
import logging
import os
import re
import time
from pathlib import Path

import numpy as np

from .config import DK1RobotConfig

logger = logging.getLogger(__name__)

# Loops whose RT thread would not exit on stop() (a wedged bus). The detached
# native thread still references its loop, so these are kept alive for the
# life of the process instead of being freed under it.
_ABANDONED_LOOPS: list = []

# Default motor configuration matching motor_chain.py: a DK1's seven motors.
DEFAULT_MOTORS = _DEFAULT_MOTORS = [
    {"name": "joint_1", "type": "DM4340",  "slave_id": 0x01, "master_id": 0x11},
    {"name": "joint_2", "type": "DM4340",  "slave_id": 0x02, "master_id": 0x12},
    {"name": "joint_3", "type": "DM4340",  "slave_id": 0x03, "master_id": 0x13},
    {"name": "joint_4", "type": "DM4310",  "slave_id": 0x04, "master_id": 0x14},
    {"name": "joint_5", "type": "DM4310",  "slave_id": 0x05, "master_id": 0x15},
    {"name": "joint_6", "type": "DM4310",  "slave_id": 0x06, "master_id": 0x16},
    {"name": "gripper",  "type": "DM4310",  "slave_id": 0x07, "master_id": 0x17},
]


# The version of what this file and the compiled loop (csrc/bindings.cpp) agree on: fields,
# calls and what they mean. Raise both together whenever one side would misread the other.
LOOP_API = 2


def extension_loop_api() -> int | None:
    """The version the compiled loop on this machine was built with. None: it is not built."""
    try:
        native = importlib.import_module("trlc_dk1_control._trlc_dk1_rt")
    except ImportError:
        return None
    # A build from before the number existed is version 1.
    return int(getattr(native, "LOOP_API", 1))


def require_matching_extension() -> None:
    """Refuse to drive motors with a compiled loop built from other code than this file."""
    built = extension_loop_api()
    if built is not None and built != LOOP_API:
        raise RuntimeError(
            f"The compiled motor loop on this machine does not match the code (it is version {built}, "
            f"the code is version {LOOP_API}). No motor was switched on. "
            "The workstation's automatic update rebuilds it. On the workstation itself: "
            "`make rt-ext-ensure` in ledream, then start again."
        )


class DK1RobotRT:
    """
    Drop-in replacement for DK1Robot using the C++ RT control loop.

    Provides the same public API as DK1Robot for use with DK1Follower
    and other orchestration code.
    """

    def __init__(self, config: DK1RobotConfig) -> None:
        try:
            from trlc_dk1_control._trlc_dk1_rt import RtControlLoop, RtLoopConfig, MotorDescriptor, MotorType
        except ImportError as e:
            raise ImportError(
                "C++ RT extension not available. Install with: "
                "pip install -e '.[rt]'"
            ) from e
        require_matching_extension()

        self._config = config
        self._RtControlLoop = RtControlLoop
        self._loop = None
        self._warned_no_accel_guard = False
        self._warned_no_release_toggle = False
        # What the gripper motor last acknowledged when the loop stopped (gripper_ctrl_mode).
        self.last_gripper_ctrl_mode = -1
        # Did the loop's thread end at the last disconnect()? False for one that was abandoned
        # (a wedged bus): it may still send.
        self.last_stop_ok = True
        # Loop-progress watchdog for health_problems(): (loop_count, monotonic time)
        # of the last health read that saw the count advance.
        self._last_progress: tuple[int, float] | None = None

        # Build RtLoopConfig from DK1RobotConfig
        rt_cfg = RtLoopConfig()
        rt_cfg.serial_port = config.serial_port
        # Older native builds predate these fields: set only what the build knows.
        for name, value in (
            ("label", config.label),
            ("tx_frame_timeout_us", int(config.tx_frame_timeout_us)),
            ("max_consecutive_tx_fail_cycles", int(config.max_consecutive_tx_fail_cycles)),
        ):
            if hasattr(rt_cfg, name):
                setattr(rt_cfg, name, value)
        rt_cfg.loop_hz = config.motor_thread_hz

        # Motor descriptors
        motor_type_map = {
            "DM4310": MotorType.DM4310,
            "DM4310_48V": MotorType.DM4310_48V,
            "DM4340": MotorType.DM4340,
            "DM4340_48V": MotorType.DM4340_48V,
        }

        # The arm's own motors where it names them (config.motors), else a DK1's.
        self._motors = list(config.motors) if config.motors is not None else _DEFAULT_MOTORS
        if len(self._motors) != 7:
            raise ValueError(f"an arm has 7 motors (6 joints and the gripper), got {len(self._motors)}")
        motors = []
        for m in self._motors:
            desc = MotorDescriptor()
            desc.name = m["name"]
            desc.type = motor_type_map[m["type"]]
            desc.slave_id = m["slave_id"]
            desc.master_id = m["master_id"]
            for key in ("q_max", "dq_max", "tau_max"):
                # Only for a motor whose own range differs from its type's.
                if m.get(key):
                    setattr(desc, key, float(m[key]))
            motors.append(desc)
        rt_cfg.motors = motors

        # What this arm differs from a DK1 in. Set only where it does, so a DK1 never
        # touches these fields (an extension built before them raises here, loudly, only
        # for an arm that needs them).
        joint_scale = np.asarray(config.gravity_comp_joint_scale, dtype=np.float64)
        for name, value, dk1 in (
            ("transport", str(config.transport), "serial"),
            ("open_settle_ms", int(config.open_settle_ms), 500),
            ("write_joint_mode_on_start", bool(config.write_joint_mode_on_start), True),
            ("clear_errors_on_start", bool(config.clear_errors_on_start), False),
            ("wrap_start_position", bool(config.wrap_start_position), False),
            ("gripper_home_at_start", bool(config.gripper_home_at_start), True),
            ("gripper_mode_on_stop", int(config.gripper_mode_on_stop), 0),
            ("gripper_mit_at_start", bool(config.gripper_mit_at_start), False),
            ("keep_on_after_failed_start", bool(config.keep_on_after_failed_start), False),
            ("max_start_gap_ms", int(config.max_start_gap_ms), 0),
            ("start_limit_slack", float(config.start_limit_slack), -1.0),
            ("unanswered_frame_limit", int(config.unanswered_frame_limit), 0),
            ("require_gravity_model", bool(config.require_gravity_model), False),
            ("comm_loss_disable_retries", int(config.comm_loss_disable_retries), 0),
            ("resume_from_last_sent", bool(config.resume_from_last_sent), False),
        ):
            if value != dk1:
                self._set_capability(rt_cfg, name, value)
        if not np.array_equal(joint_scale, np.ones(6)):
            self._set_capability(rt_cfg, "gravity_comp_joint_scale", joint_scale)

        # Gains
        rt_cfg.default_kp = np.asarray(config.arm_kp, dtype=np.float64)
        rt_cfg.default_kd = np.asarray(config.arm_kd, dtype=np.float64)

        # Joint limits (flatten from (6,2) to (12,) interleaved [lo0,hi0,...])
        limits = np.asarray(config.joint_pos_limits, dtype=np.float64)
        rt_cfg.joint_pos_limits = limits.flatten()

        rt_cfg.joint_torque_limits = np.asarray(config.joint_torque_limits, dtype=np.float64)

        # joint_velocity_scaling caps COMMANDED motion only — the per-cycle slew
        # limit (rad/cycle, the impedance loop's position ramp). It deliberately
        # does NOT scale the over-speed SAFETY limit (joint_velocity_limits,
        # rad/s, used by the damping watchdog).
        #
        # Why decoupled: coupling them meant a cautious low scaling also tightened
        # the over-speed trip — at 0.2 the limit became ~1 rad/s, which normal
        # leader teleop exceeds, so the watchdog slammed into damping mode and the
        # arm sagged (kp→0 + gravity-comp off). The slew cap already bounds how
        # fast the loop can *command* the arm, so the over-speed watchdog stays at
        # the physical limit as a true backstop for instability / external push /
        # motor runaway. See agent_skills/eval-safety.md.
        vel_scale = float(np.clip(config.joint_velocity_scaling, 1e-3, 1.0))
        if vel_scale != 1.0:
            logger.info(
                "DK1RobotRT: joint_velocity_scaling=%.3f → scaling max_pos_delta_per_cycle "
                "(commanded slew) only; over-speed limit kept at physical max.",
                vel_scale,
            )
        rt_cfg.joint_velocity_limits = np.asarray(config.joint_velocity_limits, dtype=np.float64)
        rt_cfg.max_pos_delta_per_cycle = np.asarray(config.max_pos_delta_per_cycle, dtype=np.float64) * vel_scale
        # Acceleration guard: rad/s² → rad/cycle² at the RT loop rate. Deliberately
        # NOT multiplied by vel_scale — it bounds how fast the slew ramp may build
        # up, independent of how fast it is allowed to go.
        accel_limits = np.asarray(config.joint_accel_limits, dtype=np.float64)
        if np.any(accel_limits > 0.0):
            logger.info(
                "DK1RobotRT: joint_accel_limits=%s rad/s² → acceleration guard on the "
                "commanded slew ramp (0 = off for that joint).",
                np.array2string(accel_limits, precision=1),
            )
        rt_cfg.max_accel_per_cycle2 = accel_limits / (config.motor_thread_hz**2)
        rt_cfg.limit_buffer = float(config.limit_buffer)

        # Gravity compensation
        if config.mjcf_path:
            rt_cfg.model_path = str(Path(config.mjcf_path).resolve())
        rt_cfg.gravity_comp_scale = config.gravity_comp_scale

        # Safety
        rt_cfg.command_timeout_s = config.command_timeout_s
        rt_cfg.overcurrent_threshold = config.overcurrent_threshold
        rt_cfg.overspeed_threshold = config.overspeed_threshold
        rt_cfg.min_motors_required = config.min_motors_required
        rt_cfg.gripper_cal_timeout_s = config.gripper_cal_timeout_s
        rt_cfg.max_consecutive_empty_cycles = config.max_consecutive_empty_cycles

        # Gripper
        rt_cfg.gripper_open_pos = config.gripper_open_pos
        rt_cfg.gripper_closed_pos = config.gripper_closed_pos
        rt_cfg.max_gripper_torque_nm = config.max_gripper_torque_nm
        if config.strong_gripper_torque_nm > 0.0:
            # Set only when on, so the default path never touches the new fields
            # (an extension built before them raises here, loudly, only when used).
            rt_cfg.strong_gripper_torque_nm = config.strong_gripper_torque_nm
        if config.telemetry:
            # Set only when on, like strong grip: the default path never touches it.
            # An extension built before telemetry has no such field: the arm still
            # connects, without the log (start_follower says so).
            if hasattr(rt_cfg, "telemetry"):
                rt_cfg.telemetry = True
            else:
                logger.warning("DK1RobotRT: the RT extension predates telemetry (make rt-ext-ensure): no detailed log")
        rt_cfg.torque_constant = config.DM4310_TORQUE_CONSTANT
        rt_cfg.emit_velocity_scale = config.EMIT_VELOCITY_SCALE
        rt_cfg.emit_current_scale = config.EMIT_CURRENT_SCALE
        rt_cfg.disable_torque_on_disconnect = config.disable_torque_on_disconnect

        # ④ Optional CPU pinning / priority for the SCHED_FIFO control thread,
        # opt-in via env (defaults keep the C++ values: priority 80, affinity
        # -1 = unpinned). Pinning only buys jitter reduction under contention;
        # for *true* isolation the target core must also be kept clear of other
        # work (kernel `isolcpus=` / a cpuset), which is a system-config step.
        aff = os.environ.get("LEROBOT_RT_CPU_AFFINITY", "").strip()
        if aff:
            try:
                rt_cfg.rt_cpu_affinity = int(aff)
                if rt_cfg.rt_cpu_affinity >= 0:
                    logger.info("DK1RobotRT: pinning control loop to CPU %d", rt_cfg.rt_cpu_affinity)
                else:
                    logger.info("DK1RobotRT: CPU pinning disabled (affinity %d)", rt_cfg.rt_cpu_affinity)
            except ValueError:
                logger.warning("DK1RobotRT: ignoring bad LEROBOT_RT_CPU_AFFINITY=%r", aff)
        prio = os.environ.get("LEROBOT_RT_PRIORITY", "").strip()
        if prio:
            try:
                rt_cfg.rt_priority = int(prio)
                logger.info("DK1RobotRT: control-loop SCHED_FIFO priority %d", rt_cfg.rt_priority)
            except ValueError:
                logger.warning("DK1RobotRT: ignoring bad LEROBOT_RT_PRIORITY=%r", prio)

        self._rt_cfg = rt_cfg

    @staticmethod
    def _set_capability(rt_cfg, name: str, value) -> None:
        if not hasattr(rt_cfg, name):
            raise RuntimeError(
                f"The compiled RT extension is older than this arm needs (it has no {name!r}). "
                "Rebuild it with `make rt-ext-ensure`."
            )
        setattr(rt_cfg, name, value)

    @property
    def config(self) -> DK1RobotConfig:
        """The config this loop was made from."""
        return self._config

    def connect(self) -> None:
        """Start the C++ RT control loop."""
        self._loop = self._RtControlLoop(self._rt_cfg)
        try:
            self._loop.start()
        except RuntimeError as exc:
            # Turn the C++ "only N/M motors responded" error into a clear,
            # copy-pasteable diagnosis (E-STOP/power vs a single dead motor).
            self._explain_motor_init_failure(exc)
            raise
        # RT scheduling is applied inside the RT thread, AFTER mlockall — which on
        # the FIRST loop can take a second or two while it locks the whole
        # process's pages (torch/mujoco/CUDA). is_rt_active() therefore reads
        # False if polled right after start() (and the second arm's mlockall is
        # fast, so the two arms would disagree — exactly the spurious "RT NOT
        # active" warning). The loop already prints the AUTHORITATIVE status to
        # stderr ("RT scheduling active (SCHED_FIFO priority N)" or "RT scheduling
        # not available, using default scheduler"), so we don't re-derive it here.
        logger.info("DK1RobotRT connected (RT scheduling status printed by the loop)")

    def _explain_motor_init_failure(self, exc: RuntimeError) -> None:
        """Log a human/LM-friendly diagnosis for a motor-init failure.

        Distinguishes the two common causes from the count of motors that
        answered: NONE responding ⇒ E-STOP engaged or the arm's motor power is
        off (the USB-CAN adapter still enumerates on USB power, so the port
        opens but nothing replies); SOME responding ⇒ power reaches the bus, so
        it's a per-motor fault (power/CAN connector or a mis-set CAN ID) on the
        silent one(s). No-op for unrelated RuntimeErrors."""
        msg = str(exc)
        if "motors responded" not in msg and "Motor initialization failed" not in msg:
            return
        port = getattr(self._config, "serial_port", "?")
        m = re.search(r"(\d+)\s*/\s*(\d+)\s+arm motors responded", msg)
        responded, total = (int(m.group(1)), int(m.group(2))) if m else (None, None)
        missing = re.findall(r"MISSING:\s+(\S+)", msg)
        L = ["", "=" * 72, f"  ⛔ ARM CONNECT FAILED — port {port}"]
        if responded is not None:
            L.append(f"     {responded}/{total} motors responded"
                     + (f"; silent: {', '.join(missing)}" if missing else ""))
        if responded == 0:
            L += [
                "     → NONE of the motors answered. The USB-CAN adapter is",
                "       USB-powered, so the serial port still opened — but no motor",
                "       replied. This almost always means one of:",
                "         • the E-STOP is engaged, or",
                "         • this arm's motor power supply (24/48 V) is OFF.",
                "       Fix: release the E-STOP / switch motor power on, then retry.",
            ]
        elif responded and missing:
            L += [
                "     → Some motors answered, so power DOES reach the bus — this",
                "       looks like a per-motor fault on the silent one(s):",
                f"         • check the power + CAN connector for: {', '.join(missing)}",
                "         • reseat the CAN daisy-chain link feeding them",
                "         • verify their CAN IDs (a wrong ID looks like a missing motor)",
            ]
        elif responded is None:
            L += [
                "     → Could not parse the motor count. Raw error:",
                f"       {msg.splitlines()[0]}",
                "       Check the E-STOP, the arm's motor power, and the CAN cable.",
            ]
        L += ["=" * 72, ""]
        logger.error("\n".join(L))

    def disconnect(self) -> None:
        """Stop the C++ RT control loop. Never hangs: the native stop() is bounded
        and releases the GIL."""
        if self._loop is not None:
            stopped = self._loop.stop()
            self.last_stop_ok = stopped is not False
            mode = getattr(self._loop, "gripper_ctrl_mode", None)
            self.last_gripper_ctrl_mode = int(mode()) if mode is not None else -1
            if stopped is False:
                # The RT thread did not exit (a wedged bus) and was detached; it
                # still references the loop object, so it must never be freed.
                _ABANDONED_LOOPS.append(self._loop)
                logger.error(
                    "DK1RobotRT%s: the RT thread did not exit and was abandoned — "
                    "the arm's motor bus is wedged; check its CAN cable/connectors and "
                    "motor power, then power-cycle the arm before the next session",
                    f" ({self._config.label})" if self._config.label else "",
                )
            self._loop = None
            self._last_progress = None
        logger.info("DK1RobotRT disconnected")

    def command_joint_pos(self, q_des: np.ndarray) -> None:
        """Set target joint positions for the 6 arm joints (radians)."""
        if q_des.shape != (6,):
            raise ValueError(f"Expected shape (6,), got {q_des.shape}")
        if self._loop is not None:
            self._loop.command_joint_pos(np.asarray(q_des, dtype=np.float64))

    def command_gripper(self, normalized_pos: float) -> None:
        """Set gripper target (0.0=open, 1.0=closed)."""
        if self._loop is not None:
            self._loop.command_gripper(float(normalized_pos))

    def get_joint_state(self) -> dict[str, np.ndarray]:
        """Return arm joint state as dict with 'pos', 'vel', 'torque' arrays."""
        if self._loop is None:
            return {
                "pos": np.zeros(6),
                "vel": np.zeros(6),
                "torque": np.zeros(6),
            }
        state = self._loop.get_joint_state()
        return {
            "pos": np.array(state.pos),
            "vel": np.array(state.vel),
            "torque": np.array(state.torque),
        }

    def get_gripper_state(self) -> dict[str, float]:
        """Return normalized gripper position and torque."""
        if self._loop is None:
            return {"pos": 0.0, "torque": 0.0}
        state = self._loop.get_gripper_state()
        return {"pos": state.pos, "torque": state.torque}

    # --- A gripper whose stops the caller finds (config.gripper_home_at_start False) ---

    def get_gripper_motor_state(self) -> dict[str, float]:
        """The gripper motor itself: position (rad), speed (rad/s), torque (Nm)."""
        if self._loop is None:
            return {"pos": 0.0, "vel": 0.0, "torque": 0.0}
        state = self._loop.get_gripper_motor_state()
        return {"pos": state.pos, "vel": state.vel, "torque": state.torque}

    def set_gripper_range(self, open_pos: float, closed_pos: float) -> None:
        """Where gripper command 0 (open) and 1 (closed) are, as motor positions in rad."""
        self._loop.set_gripper_range(float(open_pos), float(closed_pos))

    def set_gripper_drive(self, drive: str) -> None:
        """What the gripper motor gets from the next cycle on: ``"position"`` (target with
        a speed and a current limit, motor mode 4), ``"rest"`` (no torque) or ``"mit"``
        (the command of :meth:`command_gripper_mit`). The loop writes the control mode
        this needs into the motor's memory when it changes."""
        from trlc_dk1_control._trlc_dk1_rt import GripperDrive

        self._loop.set_gripper_drive(
            {"position": GripperDrive.POSITION, "rest": GripperDrive.REST, "mit": GripperDrive.MIT}[drive]
        )

    def command_gripper_mit(self, kp: float, kd: float, q: float, dq: float, tau: float) -> None:
        """The gripper motor's MIT command while its drive is ``"mit"``. Not refreshed for
        ``command_timeout_s``, the gripper rests."""
        self._loop.command_gripper_mit(float(kp), float(kd), float(q), float(dq), float(tau))

    def gripper_ctrl_mode(self) -> int:
        """The control mode the gripper motor last acknowledged (1 MIT, 4 position with
        force limit), -1 = none yet. Still readable after ``disconnect()`` through
        :attr:`last_gripper_ctrl_mode`."""
        return int(self._loop.gripper_ctrl_mode()) if self._loop is not None else self.last_gripper_ctrl_mode

    def loop_count(self) -> int:
        """How many cycles the loop has run: it changes with every cycle that reached the motors."""
        return int(self._loop.get_health().loop_count) if self._loop is not None else 0

    def motor_state_codes(self) -> list[int]:
        """The state code of each motor's last reply (1 = on, 0 = off, 8 and up = a fault)."""
        if self._loop is None:
            return []
        return [int(c) for c in getattr(self._loop.get_health(), "motor_state_code", [])]

    def get_state_at(self, ts_ns: int) -> dict | None:
        """Return joint+gripper state at-or-before ``ts_ns``, or ``None`` if unavailable.

        Wraps the C++ ``get_state_at`` ring lookup, flattening the result into a
        dict shaped like ``get_joint_state()`` + ``get_gripper_state()`` combined,
        plus the actual capture timestamp the ring used (so the caller can audit
        how stale the alignment is).

        ``None`` is returned when the requested time predates the oldest sample
        in the ring (~1 s at 250 Hz), or when no samples have been captured yet,
        or when the RT loop isn't running. The caller should then fall back to
        the "latest" API.
        """
        if self._loop is None:
            return None
        # Older native (_trlc_dk1_rt) builds predate this ring-lookup API. Degrade
        # to the "latest" path — follower.get_observation() already falls back to
        # get_joint_state/get_gripper_state when this returns None — instead of
        # raising AttributeError, which killed the 250 Hz state publisher on its
        # first tick and left every episode .rrd empty. (Rebuild the extension to
        # restore at-or-before-ts alignment for OBS_ALIGN=1.)
        get_at = getattr(self._loop, "get_state_at", None)
        if get_at is None:
            return None
        snap = get_at(ts_ns)
        if snap is None:
            return None
        return {
            "ts_mono_ns": snap.ts_mono_ns,
            "joint_pos": np.array(snap.joints.pos),
            "joint_vel": np.array(snap.joints.vel),
            "joint_torque": np.array(snap.joints.torque),
            "gripper_pos": snap.gripper.pos,
            "gripper_torque": snap.gripper.torque,
        }

    def set_accel_guard(self, enabled: bool) -> None:
        """Enable/disable the slew ramp's acceleration guard at runtime.

        Used by the DAgger strategy to bypass the guard while a human
        intervenes (leader teleop is continuous, so the guard only adds lag)
        and restore it before handing control back to the policy. The
        slew-rate cap itself is unaffected.
        """
        if self._loop is None:
            return
        # Older native (_trlc_dk1_rt) builds predate this toggle. Warn once and
        # keep running with the guard permanently on (its compiled-in behavior)
        # rather than raising AttributeError mid-intervention.
        setter = getattr(self._loop, "set_accel_guard", None)
        if setter is None:
            if not self._warned_no_accel_guard:
                logger.warning(
                    "DK1RobotRT: compiled RT extension predates set_accel_guard — "
                    "acceleration guard stays on. Rebuild with `make rt-ext-ensure`."
                )
                self._warned_no_accel_guard = True
            return
        setter(enabled)

    def set_disable_torque_on_disconnect(self, enabled: bool) -> bool:
        """Choose at runtime whether ``disconnect()`` releases (disables) the motors.

        Overrides ``DK1RobotConfig.disable_torque_on_disconnect`` for the running
        loop. The session layer arms it only once the arm is verifiably parked
        at its rest pose — a released arm that isn't parked falls — so a crash
        or abort mid-session keeps the config default (motors hold position).

        Returns True when the loop took the setting. False when there is no
        loop, or the compiled extension predates the toggle — ``disconnect()``
        then keeps following the config value (warned once so a stale build on
        a rig is visible).
        """
        if self._loop is None:
            return False
        setter = getattr(self._loop, "set_disable_torque_on_disconnect", None)
        if setter is None:
            if not self._warned_no_release_toggle:
                logger.warning(
                    "DK1RobotRT: compiled RT extension predates "
                    "set_disable_torque_on_disconnect — disconnect keeps "
                    "disable_torque_on_disconnect=%s from the config. Rebuild with "
                    "`make rt-ext-ensure`.",
                    self._config.disable_torque_on_disconnect,
                )
                self._warned_no_release_toggle = True
            return False
        setter(bool(enabled))
        return True

    # The C++ loop's warmup phase (refresh-only cycles before MIT control starts).
    # Mirrors WARMUP_CYCLES in csrc/control_loop.cpp — the comm-loss watchdog only
    # arms after warmup, so a health verdict needs warmup + max_consecutive_empty_cycles
    # loop cycles before "no comm_loss" actually means "the bus answered".
    _CPP_WARMUP_CYCLES = 10

    def health_problems(self, wait_for_verdict_s: float = 2.0) -> list[str]:
        """Return human-readable RT-loop health problems (``[]`` = healthy).

        The C++ loop latches failures instead of raising: motor-bus comm loss
        DISABLES the motors once and then silently drops every later command
        (recovery only via ``reset_errors()``), and the safety watchdog's
        damping mode leaves the arm limp. Callers that are about to trust the
        arm (rollout setup, episode start) should poll this and abort loudly
        on problems — see the 2026-08-17 eval that ran 29 s against arms whose
        loops had comm-loss-disabled themselves 150 ms after connect.

        When polled earlier than the watchdog can have delivered a verdict
        (right after ``connect()``), blocks up to ``wait_for_verdict_s`` for
        the loop to pass warmup + ``max_consecutive_empty_cycles`` cycles, so
        "healthy" is never just "not checked yet".
        """
        if self._loop is None:
            return ["RT control loop is not running (not connected)"]
        get_health = getattr(self._loop, "get_health", None)
        if get_health is None:
            if not getattr(self, "_warned_no_health", False):
                logger.warning(
                    "DK1RobotRT: compiled RT extension predates get_health — health "
                    "checks are no-ops. Rebuild with `make rt-ext-ensure`."
                )
                self._warned_no_health = True
            return []

        verdict_cycles = self._CPP_WARMUP_CYCLES + int(self._rt_cfg.max_consecutive_empty_cycles)
        deadline = time.monotonic() + max(wait_for_verdict_s, 0.0)
        health = get_health()
        while health.loop_count <= verdict_cycles and time.monotonic() < deadline:
            time.sleep(0.02)
            health = get_health()

        problems: list[str] = []
        if not self._loop.is_running():
            problems.append("RT control loop thread has exited")
        else:
            stalled_s = self._loop_stalled_s(int(health.loop_count))
            if stalled_s is not None:
                problems.append(
                    f"RT control loop stalled (no cycles for {stalled_s:.1f} s): the motor "
                    "bus writes are blocked — check this arm's CAN cable/connectors and "
                    "motor power"
                )
        if health.comm_loss and getattr(health, "tx_stalled", False):
            problems.append(
                "CAN TX stalled: the USB-CAN adapter stopped taking motor frames for "
                f"{self._rt_cfg.max_consecutive_tx_fail_cycles} consecutive cycles, the RT "
                "loop latched comm loss and now drops every command — check this arm's "
                "CAN cable/connectors and motor power, then reconnect"
            )
        elif health.comm_loss:
            problems.append(
                "motor-bus comm loss: the RT loop got 0 bytes from the motors for "
                f"{self._rt_cfg.max_consecutive_empty_cycles} consecutive cycles, sent DISABLE, "
                "and now silently drops every command — check the E-STOP and this arm's "
                "24/48 V motor power, then reconnect"
            )
        elif any(health.motor_stale):
            motors = getattr(self, "_motors", _DEFAULT_MOTORS)
            stale = [
                motors[i]["name"]
                for i, is_stale in enumerate(health.motor_stale)
                if is_stale and i < len(motors)
            ]
            problems.append(
                f"no recent feedback from motor(s): {', '.join(stale)} — check their "
                "power/CAN connectors"
            )
        if health.damping_mode:
            problems.append(
                "safety watchdog tripped into damping mode (overcurrent_count="
                f"{health.overcurrent_count}, overspeed_count={health.overspeed_count}) — "
                "the arm is limp until errors are reset"
            )
        return problems

    # A 250 Hz loop that has not advanced for this long is wedged, not jittery
    # (> 50 missed cycles; the OS scheduler never holds a SCHED_FIFO thread that long).
    _STALL_AFTER_S = 0.25

    def _loop_stalled_s(self, loop_count: int) -> float | None:
        """Seconds the RT loop's cycle counter has not moved, once past
        ``_STALL_AFTER_S``; None while it advances. get_health() is a lock-free
        seqlock read, so this works even when the RT thread itself is wedged —
        and on native builds that predate the TX watchdog."""
        now = time.monotonic()
        last = self._last_progress
        if last is None or loop_count != last[0]:
            self._last_progress = (loop_count, now)
            return None
        idle = now - last[1]
        return idle if idle > self._STALL_AFTER_S else None

    def get_perf(self):
        """Return performance snapshot from the RT loop."""
        if self._loop is None:
            return None
        return self._loop.get_perf()

    def telemetry_enabled(self) -> bool:
        """True when the RT loop keeps per-cycle telemetry (config.telemetry)."""
        fn = getattr(self._loop, "telemetry_enabled", None) if self._loop is not None else None
        return bool(fn()) if fn is not None else False

    def read_telemetry(self, from_idx: int, max_count: int = 4096) -> tuple[np.ndarray, int, int]:
        """Raw telemetry slots from ``from_idx`` on: ``(bytes (n, slot_size), next_idx,
        dropped)``. View the bytes with ``lerobot_robot_trlc_dk1.telemetry.slot_dtype()``.
        Copies from the RT ring only, no bus traffic."""
        if self._loop is None:
            return np.zeros((0, 0), dtype=np.uint8), int(from_idx), 0
        data, nxt, dropped = self._loop.read_telemetry(int(from_idx), int(max_count))
        return np.asarray(data), int(nxt), int(dropped)

    def read_cycle_times(self, n: int = 10000) -> np.ndarray:
        """Return array of recent cycle times in microseconds."""
        if self._loop is None:
            return np.array([], dtype=np.float32)
        return self._loop.read_cycle_times(n)
