from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

_REPO_ROOT = Path(__file__).parent.parent
_DEFAULT_URDF = str(_REPO_ROOT / "urdf" / "follower" / "TRLC-DK1-Follower.urdf")


DM4310_IDX = 0   # Limit_Param[0] = [12.5, 30, 10]
DM4340_IDX = 2   # Limit_Param[2] = [12.5, 8, 28]

DM4310_Q_MAX = 12.5    # rad
DM4310_DQ_MAX = 30.0   # rad/s
DM4310_T_MAX = 10.0    # Nm

DM4340_Q_MAX = 12.5    # rad
DM4340_DQ_MAX = 8.0    # rad/s  (52.5 rpm)
DM4340_T_MAX = 28.0    # Nm

# MIT gain ranges (from DM_CAN.py float_to_uint constraints)
KP_MAX = 500.0
KD_MAX = 5.0


@dataclass
class DK1RobotConfig:
    """All tunable parameters for the TRLC-DK1 control stack."""

    # Serial communication
    serial_port: str = "/dev/ttyACM0"
    # Which arm this is ("left"/"right"; "" for a single arm): tags the RT loop's
    # log lines ("[left cycle 123] COMM ERROR ...").
    label: str = ""
    serial_timeout: float = 0.005   # 5 ms — must be short for 250 Hz loop

    # Thread rates
    motor_thread_hz: float = 250.0
    server_thread_hz: float = 250.0

    # MIT PD gains for 6 arm joints [j1, j2, j3, j4, j5, j6]
    arm_kp: np.ndarray = field(
        default_factory=lambda: np.array([100.0, 100.0, 100.0, 20.0, 20.0, 10.0])
    )
    arm_kd: np.ndarray = field(
        default_factory=lambda: np.array([5.0, 5.0, 4.0, 1.0, 1.0, 1.0])
    )

    # Joint position limits (radians), shape (6, 2) — [min, max] per joint.
    # Kept in sync with the <limit> tags in the follower URDF so the gravity-comp
    # model (MuJoCo) and the commanded-position clamp agree — a mismatch lets the
    # server command into a region MuJoCo treats as a limit violation, which
    # injects a spurious constraint torque into the gravity-comp feedforward.
    joint_pos_limits: np.ndarray = field(
        default_factory=lambda: np.array([
            [-2.0943951023931953,  2.0943951023931953],   # joint_1  (-120° / +120°)
            [-0.08726646259971647, 3.141592653589793 ],   # joint_2  (  -5° / +180°)
            [-0.08726646259971647, 4.71238898038469  ],   # joint_3  (  -5° / +270°)
            [-1.95,                1.5707963267948966],   # joint_4  (-111.7° / +90°)
            [-1.5707963267948966,  1.5707963267948966],   # joint_5  ( -90° /  +90°)
            [-2.0943951023931953,  2.0943951023931953],   # joint_6  (-120° / +120°)
        ])
    )

    # Joint torque limits (Nm) per joint — matches motor T_MAX
    joint_torque_limits: np.ndarray = field(
        default_factory=lambda: np.array([28.0, 28.0, 28.0, 10.0, 10.0, 10.0])
    )

    # URDF path (used for kinematics / visualisation)
    urdf_path: str = _DEFAULT_URDF

    # Gravity compensation
    mjcf_path: str = _DEFAULT_URDF   # path to MuJoCo XML; empty = gravity comp disabled
    gravity_comp_scale: float = 1.0  # tune empirically

    # Joint velocity limits (rad/s) per joint — operational safety limit
    joint_velocity_limits: np.ndarray = field(
        default_factory=lambda: np.array([5.0, 5.0, 5.0, 15.0, 15.0, 15.0])
    )

    # Slew rate limit: max position change per cycle (rad/cycle) per joint
    # At 250 Hz: 0.02 rad/cycle = 5 rad/s, 0.06 rad/cycle = 15 rad/s. 0.0 disables.
    max_pos_delta_per_cycle: np.ndarray = field(
        default_factory=lambda: np.array([0.02, 0.02, 0.02, 0.06, 0.06, 0.06])
    )

    # Multiplier applied to joint_velocity_limits and max_pos_delta_per_cycle when the
    # config is fed into the C++ RT loop. Lets the operator dial down speed at runtime
    # (e.g. for first-run policy eval) without editing the per-joint defaults above.
    # Range (0, 1]. Values outside this range are clamped at the call site.
    joint_velocity_scaling: float = 1.0

    # Acceleration guard (rad/s²) per joint: caps how fast the RT loop's slew ramp may
    # build up commanded velocity, so a policy jumping from rest to a distant pose
    # accelerates smoothly instead of stepping straight to the slew cap (the torque
    # transient of that velocity step on all joints at once is what browns out the
    # supply). Steady motion below the slew cap is untouched — the guard only rounds
    # off discontinuities. 0 disables per joint (default: off). NOT scaled by
    # joint_velocity_scaling (same decoupling rationale as joint_velocity_limits).
    joint_accel_limits: np.ndarray = field(default_factory=lambda: np.zeros(6))

    # Safety watchdog
    command_timeout_s: float = 0.5    # warn (but keep holding last target) after this idle period
    overcurrent_threshold: int = 20   # consecutive over-limit torque counts before damping
    overspeed_threshold: int = 5      # consecutive over-limit velocity counts before damping
    min_motors_required: int = 6      # throw if fewer arm motors respond during init
    gripper_cal_timeout_s: float = 10.0  # wall-clock timeout for gripper calibration

    # Communication loss detection
    max_consecutive_empty_cycles: int = 50  # cycles with 0 bytes before comm loss (200ms at 250Hz)
    # TX side of the comm-loss watchdog: a motor-frame write gets this long before it
    # fails (the RT thread never blocks on a USB-CAN adapter that stopped draining),
    # and this many consecutive cycles with a failed write latch comm loss.
    tx_frame_timeout_us: int = 500
    max_consecutive_tx_fail_cycles: int = 50

    # Shutdown
    disable_torque_on_disconnect: bool = True

    # Gripper parameters
    gripper_open_pos: float = 0.0     # rad offset from hard stop after calibration
    gripper_closed_pos: float = -4.7  # rad
    max_gripper_torque_nm: float = 1.0
    # Strong grip (csrc/strong_grip.h): strong_gripper_torque_nm > 0 = on. The
    # gripper current limit is that value (max 3 Nm), gripper commands are
    # accepted up to 1.10, and the reported position is not clamped at 1.0.
    strong_gripper_torque_nm: float = 0.0
    # Per-cycle telemetry ring in the RT loop (csrc/telemetry.h), drained by
    # lerobot_robot_trlc_dk1/telemetry.py for telemetry logs. Off by default.
    telemetry: bool = False
    DM4310_TORQUE_CONSTANT: float = 0.945  # Nm/A
    EMIT_VELOCITY_SCALE: float = 100.0     # rad/s multiplier for EMIT mode
    EMIT_CURRENT_SCALE: float = 1000.0     # A multiplier for EMIT mode

    # --- What an arm can differ in. Every default below is a DK1's, so a DK1 needs none
    # of them. Another arm on the same motors is described with them (csrc/control_loop.h
    # says what each does in the loop) and runs on the same loop.
    # How the motors are reached: "serial" (a serial USB-CAN board at serial_port) or
    # "socketcan" (serial_port is then a CAN interface name).
    transport: str = "serial"
    # Wait after the bus is opened before the first frame (a serial board needs it).
    open_settle_ms: int = 500
    # Commanded joint targets stay this far (rad) inside joint_pos_limits. 0 for an arm
    # that rests on a joint limit: it could otherwise never be sent to its rest pose.
    limit_buffer: float = 0.05
    # The seven motors, joints 1 to 6 then the gripper: dicts with name, type ("DM4310",
    # "DM4340", ...), slave_id, master_id and, where the motor's own ranges differ from its
    # type's, q_max / dq_max / tau_max. None = a DK1's (rt_robot.DEFAULT_MOTORS).
    motors: list[dict] | None = None
    # Per joint, on top of gravity_comp_scale.
    gravity_comp_joint_scale: np.ndarray = field(default_factory=lambda: np.ones(6))
    # Write MIT into the joints' control mode register at start (motor memory, not flash).
    write_joint_mode_on_start: bool = True
    # Clear latched motor faults before switching the motors on (motors with a CAN timeout).
    clear_errors_on_start: bool = False
    # Count every motor's position from the turn it is in at start.
    wrap_start_position: bool = False
    # The loop homes the gripper at start and stores the open stop as the motor's zero.
    # False: the loop writes and moves nothing on the gripper, and the caller finds its
    # stops with the loop running (DK1RobotRT.set_gripper_drive / set_gripper_range).
    gripper_home_at_start: bool = True
    # On disconnect, a gripper motor the loop switched to mode 4 is switched off and set
    # back to this control mode (1 = MIT). 0 = left as it is.
    gripper_mode_on_stop: int = 0
    # Only without gripper_home_at_start: the caller read another control mode than MIT from
    # the gripper motor (a run that was killed left it in mode 4). The start then switches
    # the motor off and writes MIT into its memory before it is switched on.
    gripper_mit_at_start: bool = False
    # A start that fails switches every motor off again. True: it leaves them as they are,
    # for an arm whose motors were on before the start and carry it.
    keep_on_after_failed_start: bool = False
    # The motors switch themselves off when no command comes for a set time (their CAN
    # timeout). A start whose first command would come later than this many ms after the
    # first motor was switched on is refused. 0: these motors have no such timeout.
    max_start_gap_ms: int = 0
    # A start is refused when a joint stands further than this (rad) outside its range.
    # Negative: no such check.
    start_limit_slack: float = -1.0
    # For a bus whose adapter jams when frames get no answer (a CAN adapter whose arm has no
    # power): the loop never has more than this many frames out without any reply, and a
    # start is refused when its first frame gets no answer. 0: no limit. Else at least 9.
    unanswered_frame_limit: int = 0
    # A start is refused when the gravity model (mjcf_path) cannot be loaded, also when none is
    # named. False: the loop warns and runs without gravity torques.
    require_gravity_model: bool = False
    # After comm loss the loop sends the switch-off frames once. More than 0: when the
    # adapter refused one, they are sent again in the next cycle, this many times at most.
    comm_loss_disable_retries: int = 0
    # A joint whose command did not reach its motor in a cycle (the loop sent none into a bus
    # that answers nothing, or the adapter refused the write) goes on from the last target
    # the motor was sent, at the slew rate and with the acceleration guard from zero.
    # False: its target runs on through such cycles and the first command that is written
    # again asks for all of that way at once.
    resume_from_last_sent: bool = False


def DK1_DEFAULT_CONFIG(serial_port: str, mjcf_path: str = _DEFAULT_URDF) -> DK1RobotConfig:
    """Return a default DK1RobotConfig for the standard 6-DOF arm + gripper."""
    return DK1RobotConfig(
        serial_port=serial_port,
        mjcf_path=mjcf_path,
    )
