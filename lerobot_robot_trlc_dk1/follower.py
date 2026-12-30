#   Copyright 2025 The Robot Learning Company UG (haftungsbeschränkt). All rights reserved.
#
#   Licensed under the Apache License, Version 2.0 (the "License");
#   you may not use this file except in compliance with the License.
#   You may obtain a copy of the License at
#
#       http://www.apache.org/licenses/LICENSE-2.0
#
#   Unless required by applicable law or agreed to in writing, software
#   distributed under the License is distributed on an "AS IS" BASIS,
#   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#   See the License for the specific language governing permissions and
#   limitations under the License.

from dataclasses import dataclass, field
from functools import cached_property
import os
import serial
import time
import logging
from typing import Any

from lerobot.cameras import CameraConfig
from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.robots import Robot, RobotConfig

from lerobot_robot_trlc_dk1 import stiff_arm, strong_grip, telemetry
from lerobot.robots.utils import ensure_safe_goal_position
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from lerobot_robot_trlc_dk1.motors.DM_Control_Python.DM_CAN import *

logger = logging.getLogger(__name__)


def map_range(x: float, in_min: float, in_max: float, out_min: float, out_max: float) -> float:
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min


@RobotConfig.register_subclass("dk1_follower")
@dataclass
class DK1FollowerConfig(RobotConfig):
    port: str
    disable_torque_on_disconnect: bool = False
    joint_velocity_scaling: float = 0.2
    # Optional acceleration guard (rad/s², all joints; 0 = off): caps how fast the RT
    # loop may build up commanded velocity, so a jerky policy jump from rest ramps up
    # smoothly instead of spiking torque (and supply current) on every joint at once.
    # Smooth motion is untouched. rt_impedance mode only.
    joint_accel_limit: float = 0.0
    max_gripper_torque: float = 1.0 # Nm (/0.00875m spur gear radius = 114N gripper force)
    # Strong grip (strong_grip.py): torque > 0 = on (gripper limit while on, max 3
    # Nm; commands accepted up to 1.10). rt_impedance mode only.
    strong_gripper_torque: float = 0.0
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
    # Control mode: "pos_vel" (Python serial) or "rt_impedance" (C++ RT loop at 250Hz)
    control_mode: str = "rt_impedance"
    # Which arm this is ("left"/"right", set by the bimanual follower): tags the RT
    # loop's log lines. Empty falls back to the robot id.
    label: str = ""


class DK1Follower(Robot):
    """
    TRLC-DK1 Follower Arm designed by The Robot Learning Company.
    """

    config_class = DK1FollowerConfig
    name = "dk1_follower"

    def __init__(self, config: DK1FollowerConfig):
        super().__init__(config)
        
        # Constants for EMIT control
        self.DM4310_TORQUE_CONSTANT = 0.945  # Nm/A
        self.EMIT_VELOCITY_SCALE = 100  # rad/s
        self.EMIT_CURRENT_SCALE = 1000  # A
        
        self.JOINT_LIMITS = {
            "joint_4": (-100/180*np.pi, 100/180*np.pi),
            "joint_5": (-90/180*np.pi, 90/180*np.pi),
        }
        
        self.DM4310_SPEED = 200/60*2*np.pi   # rad/s (200  rpm | 20.94 rad/s)
        self.DM4340_SPEED = 52.5/60*2*np.pi  # rad/s (52.5 rpm | 5.49  rad/s)

        self.config = config
        self.motors = {
            "joint_1": Motor(DM_Motor_Type.DM4340, 0x01, 0x11),
            "joint_2": Motor(DM_Motor_Type.DM4340, 0x02, 0x12),
            "joint_3": Motor(DM_Motor_Type.DM4340, 0x03, 0x13),
            "joint_4": Motor(DM_Motor_Type.DM4310, 0x04, 0x14),
            "joint_5": Motor(DM_Motor_Type.DM4310, 0x05, 0x15),
            "joint_6": Motor(DM_Motor_Type.DM4310, 0x06, 0x16),
            "gripper": Motor(DM_Motor_Type.DM4310, 0x07, 0x17),
        }
        self.control = None
        self.serial_device = None
        self.bus_connected = False
        self._rt_robot = None  # DK1RobotRT instance when using rt_impedance mode
        self._telemetry = None  # telemetry.FollowerTelemetry while a telemetry log runs
        # Runtime copy of config.disable_torque_on_disconnect — see
        # set_disable_torque_on_disconnect(). Reset to the config value on connect().
        self._disable_torque_on_disconnect = config.disable_torque_on_disconnect

        self.gripper_open_pos = 0.0
        self.gripper_closed_pos = -4.7

        self.cameras = make_cameras_from_configs(config.cameras)

        # Observation alignment, same toggle + semantics as BiDK1Follower
        # (LEROBOT_OBS_ALIGN=1): a single arm that owns cameras picks the newest
        # camera kernel capture timestamp as the reference time T and samples its
        # motors (RT state ring) and every camera at-or-before T. An arm with no
        # cameras (the bimanual follower's inner arms) never derives a T itself —
        # its parent passes one in.
        _align_env = os.environ.get("LEROBOT_OBS_ALIGN", "0").strip().lower()
        self._align_observations = _align_env in ("1", "true", "yes", "on")
        self._last_observation_ref_ts_ns: int | None = None
        self._last_camera_capture_ts_ns: int | None = None

    @property
    def _motors_ft(self) -> dict[str, type]:
        return {f"{motor}.pos": float for motor in self.motors}

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        return {
            cam: (self.config.cameras[cam].height, self.config.cameras[cam].width, 3) for cam in self.cameras
        }

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._motors_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._motors_ft

    @property
    def is_connected(self) -> bool:
        bus_ok = self.bus_connected or (self._rt_robot is not None)
        return bus_ok and all(cam.is_connected for cam in self.cameras.values())

    def connect(self) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self._disable_torque_on_disconnect = self.config.disable_torque_on_disconnect
        if self.config.control_mode == "rt_impedance":
            self._connect_rt()
        else:
            if self.config.joint_accel_limit > 0.0:
                # The guard lives in the C++ RT loop's slew ramp; the serial path has
                # no per-cycle ramp to guard. Warn loudly rather than silently no-op
                # (see agent_skills/eval-safety.md on safety knobs that don't reach
                # the control loop).
                logger.warning(
                    "joint_accel_limit=%s is IGNORED in control_mode='pos_vel' — the "
                    "acceleration guard only exists in the rt_impedance C++ loop.",
                    self.config.joint_accel_limit,
                )
            if stiff_arm.factor() != 1.0:
                logger.warning("dev toggle stiff-arm is IGNORED in control_mode='pos_vel': the arms keep "
                               "their normal stiffness.")
            self.serial_device = serial.Serial(
                self.config.port, 921600, timeout=0.5)
            time.sleep(0.5)

            self.control = MotorControl(self.serial_device)
            self.bus_connected = True
            self.configure()

        connected: list = []
        try:
            for name, cam in self.cameras.items():
                try:
                    cam.connect()
                except Exception as e:
                    # The camera's own error only knows its /dev path — prefix the
                    # config key ("top" / "left_wrist" / ...) so the operator knows
                    # which camera to reconnect (same as BiDK1Follower.connect).
                    msg = e.args[0] if e.args else str(e)
                    e.args = (f"camera '{name}' failed to connect — {msg}", *e.args[1:])
                    raise
                connected.append(cam)
        except Exception:
            # Don't leave the RT loop (or the serial bus) running behind a failed
            # connect: the caller sees an exception and never calls disconnect().
            for cam in connected:
                try:
                    cam.disconnect()
                except Exception:  # noqa: BLE001 — best effort, the original error wins
                    logger.debug("%s: camera cleanup after a failed connect raised", self, exc_info=True)
            self._disconnect_bus()
            raise

    def _connect_rt(self) -> None:
        """Connect using the C++ RT control loop."""
        from trlc_dk1_control.config import DK1RobotConfig
        from trlc_dk1_control.rt_robot import DK1RobotRT

        # Dev toggle stiff-arm-asymmetric (stiff_arm.py): gains, torque trip and gripper
        # limit per arm, plus strong grip. None = off: nothing is passed, the defaults stay.
        side = stiff_arm.arm_side(self.config.label, self.config.port)
        stiff = stiff_arm.settings()
        strong_torque = self.config.strong_gripper_torque
        if strong_torque <= 0.0:
            # Dev toggle strong-grip (strong_grip.py), both arms; None = off, unchanged.
            # Also on under stiff-arm-asymmetric, with this arm's limit.
            strong = strong_grip.settings(side=side)
            if strong is not None:
                strong_torque = strong[0]
        gains = {}
        if stiff is not None:
            arm = stiff.arm(side)
            if arm is not None:
                gains = {"arm_kp": np.array(arm.kp, dtype=np.float64),
                         "arm_kd": np.array(arm.kd, dtype=np.float64),
                         "joint_torque_limits": np.array(arm.torque_limit, dtype=np.float64)}
            stiff_arm.log_on(str(self), side, arm, strong_torque)
        # Dev toggle stiff-arm: every joint's kp times one factor, the same on both arms.
        # 1.0 = off: nothing is passed.
        factor = stiff_arm.factor()
        if factor != 1.0:
            normal = DK1RobotConfig()
            scaled = stiff_arm.scaled_gains(factor, normal.arm_kp, normal.arm_kd)
            gains = {"arm_kp": np.array(scaled.kp, dtype=np.float64),
                     "arm_kd": np.array(scaled.kd, dtype=np.float64)}
            stiff_arm.log_scaled(str(self), scaled, normal.arm_kp)
        # Dev toggle richer-telemetry (telemetry.py): only in a run of the hub, which
        # names the log folder. None = off, nothing changes.
        log_dir = telemetry.log_dir()
        rt_config = DK1RobotConfig(
            serial_port=self.config.port,
            label=self.config.label or (self.config.id or ""),
            disable_torque_on_disconnect=self.config.disable_torque_on_disconnect,
            max_gripper_torque_nm=self.config.max_gripper_torque,
            strong_gripper_torque_nm=strong_torque,
            joint_velocity_scaling=self.config.joint_velocity_scaling,
            joint_accel_limits=np.full(6, max(self.config.joint_accel_limit, 0.0)),
            telemetry=log_dir is not None,
            **gains,
        )
        self._rt_robot = DK1RobotRT(rt_config)
        self._rt_robot.connect()
        self.bus_connected = True
        if log_dir is not None:
            self._telemetry = telemetry.start_follower(self._rt_robot, log_dir, self.config.label, rt_config)
        logger.info(
            f"{self} connected via C++ RT control loop "
            f"(joint_velocity_scaling={self.config.joint_velocity_scaling}, "
            f"joint_accel_limit={self.config.joint_accel_limit or 'off'})"
        )

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:

        for key, motor in self.motors.items():
            self.control.addMotor(motor)

            for _ in range(3):
                self.control.refresh_motor_status(motor)
                time.sleep(0.01)

            if self.control.read_motor_param(motor, DM_variable.CTRL_MODE) is not None:
                logger.info(f"{key} ({motor.MotorType.name}) is connected.")

                self.control.switchControlMode(motor, Control_Type.POS_VEL)
                self.control.enable(motor)
            else:
                raise Exception(
                    f"Unable to read from {key} ({motor.MotorType.name}).")

        for joint in ["joint_1", "joint_2", "joint_3"]:
            self.control.change_motor_param(self.motors[joint], DM_variable.ACC, 10.0)
            self.control.change_motor_param(self.motors[joint], DM_variable.DEC, -10.0)
            self.control.change_motor_param(self.motors[joint], DM_variable.KP_APR, 200)
            self.control.change_motor_param(self.motors[joint], DM_variable.KI_APR, 10)

        for joint in ["gripper"]:
            self.control.change_motor_param(
                self.motors[joint], DM_variable.KP_APR, 100)

        # Open gripper and set zero position
        self.control.switchControlMode(
            self.motors["gripper"], Control_Type.VEL)
        self.control.control_Vel(self.motors["gripper"], 10.0)
        while True:
            self.control.refresh_motor_status(self.motors["gripper"])
            tau = self.motors["gripper"].getTorque()
            if tau > 1.2:
                self.control.control_Vel(self.motors["gripper"], 0.0)
                self.control.disable(self.motors["gripper"])
                self.control.set_zero_position(self.motors["gripper"])
                time.sleep(0.2)
                self.control.enable(self.motors["gripper"])
                break
            time.sleep(0.01)
        self.control.switchControlMode(
            self.motors["gripper"], Control_Type.Torque_Pos)

    def get_joint_torques(self) -> dict[str, float]:
        """Per-motor torque readings (Nm), straight from the RT loop.

        NOT in ``observation_features`` on purpose: this is a side-channel
        for runtime UX (haptic feedback), not for dataset recording — adding
        torque keys to the schema would break policies trained without
        them. Returns ``{}`` outside RT mode (the Python serial path
        doesn't surface torque cheaply).

        v1 returns only the gripper torque. Arm joint torques are also
        available from ``_rt_robot.get_joint_state()["torque"]`` but are
        gravity-comp dominated at rest, which makes them unsuitable for
        "is something pushing on the arm" UX without subtracting the
        gravity model.
        """
        if self._rt_robot is None:
            return {}
        gripper_state = self._rt_robot.get_gripper_state()
        # `pos` (normalized 0..1, 0=open / 1=closed) is included alongside
        # the torque so downstream consumers can compute a numerical
        # velocity and subtract the inertia/kinetic-friction component
        # from the haptic intensity. Cheap to ship; ignored if not used.
        return {
            "gripper.torque": float(gripper_state["torque"]),
            "gripper.pos":    float(gripper_state["pos"]),
        }

    def get_observation(self, ref_ts_ns: int | None = None) -> dict[str, Any]:
        """Return motor + (optional per-arm) camera observation.

        When ``ref_ts_ns`` is given and the RT loop's state ring contains a
        sample at-or-before it, the motor readings are sourced from that
        sample (timestamp-aligned observation). The cameras are
        likewise asked for their frame at-or-before ``ref_ts_ns`` when they
        support ``read_at_or_before``. Any alignment failure falls back to
        the legacy latest-of-everything behavior — never raises.

        ``ref_ts_ns`` is a CLOCK_MONOTONIC nanosecond timestamp. Use ``None``
        (the default) to get the previous "latest" semantics.
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        # Camera reference time. Only an arm that owns cameras derives one (a
        # bimanual inner arm has none and gets ``ref_ts_ns`` from its parent).
        # Tracked whenever the cameras expose kernel timestamps (cpp backend) so
        # the timing side-file / RTC obs-age compensation work with OBS_ALIGN off
        # too; APPLIED as the reference only when alignment is on.
        if self.cameras:
            cam_ts: list[int] = []
            for cam in self.cameras.values():
                get_ts = getattr(cam, "latest_capture_time_ns", None)
                ts = get_ts() if get_ts is not None else None
                if ts is None:
                    cam_ts = []
                    break
                cam_ts.append(ts)
            cam_capture_ts_ns = max(cam_ts) if cam_ts else None
            if ref_ts_ns is None and self._align_observations:
                ref_ts_ns = cam_capture_ts_ns
            self._last_camera_capture_ts_ns = cam_capture_ts_ns
            self._last_observation_ref_ts_ns = ref_ts_ns

        obs_dict = self._read_motors(ref_ts_ns)

        # Capture images from cameras — use read_at_or_before() when alignment
        # is requested and the camera supports it; fall back to read_latest()
        # otherwise (e.g. OpenCVCamera doesn't carry kernel timestamps).
        for cam_key, cam in self.cameras.items():
            start = time.perf_counter()
            frame = None
            if ref_ts_ns is not None and hasattr(cam, "read_at_or_before"):
                frame = cam.read_at_or_before(ref_ts_ns)
            if frame is None:
                frame = cam.read_latest()
            obs_dict[cam_key] = frame
            dt_ms = (time.perf_counter() - start) * 1e3
            logger.debug(f"{self} read {cam_key}: {dt_ms:.1f}ms")

        return obs_dict

    def get_proprioception(self, ref_ts_ns: int | None = None) -> dict[str, Any]:
        """Joint/gripper observation only — no camera reads.

        Same keys and representation as ``get_observation()`` minus the images
        (``joint_1.pos`` … ``gripper.pos``, gripper normalized), so the high-rate
        state publishers (record's and DAgger's ~250 Hz .rrd state) sample the RT
        state ring without touching the cameras the recorder captures
        out-of-process — and keep sampling through a camera stall. With
        ``ref_ts_ns`` the joints are the RT-ring sample at-or-before it. Mirrors
        ``BiDK1Follower.get_proprioception``. Needs only the arm (bus / RT loop),
        not the cameras.
        """
        if not (self.bus_connected or self._rt_robot is not None):
            raise DeviceNotConnectedError(f"{self} is not connected.")
        return self._read_motors(ref_ts_ns)

    @property
    def last_observation_ref_ts_ns(self) -> int | None:
        """Reference time *applied* by the most recent ``get_observation()``
        (``None`` with alignment off or no camera timestamps). Mirrors
        ``BiDK1Follower.last_observation_ref_ts_ns``."""
        return self._last_observation_ref_ts_ns

    @property
    def last_camera_capture_ts_ns(self) -> int | None:
        """Newest camera kernel capture timestamp seen by the most recent
        ``get_observation()``, regardless of the alignment toggle (``None`` for
        the opencv backend / before the first frame). The rollout's RTC engine
        uses it for observation-age compensation and the timing side-files
        record it. Mirrors ``BiDK1Follower.last_camera_capture_ts_ns``."""
        return self._last_camera_capture_ts_ns

    def _read_motors(self, ref_ts_ns: int | None = None) -> dict[str, Any]:
        """The motor block of an observation (``<motor>.pos``), RT-ring aligned to
        ``ref_ts_ns`` when given and available, else the latest sample."""
        start = time.perf_counter()
        obs_dict: dict[str, Any] = {}

        if self._rt_robot is not None:
            motor_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
            aligned = None
            if ref_ts_ns is not None:
                aligned = self._rt_robot.get_state_at(ref_ts_ns)
            if aligned is not None:
                # Aligned read: sample from the state ring at-or-before ref_ts_ns.
                joint_pos = aligned["joint_pos"]
                gripper_pos = aligned["gripper_pos"]
                # Normalize gripper_pos to [0, 1] like the latest API does. The
                # C++ side already applied this for the snapshot, so use as-is.
                for i, name in enumerate(motor_names):
                    obs_dict[f"{name}.pos"] = float(joint_pos[i])
                obs_dict["gripper.pos"] = float(gripper_pos)
            else:
                # Latest-via-seqlock (legacy / fallback when alignment isn't available).
                joint_state = self._rt_robot.get_joint_state()
                gripper_state = self._rt_robot.get_gripper_state()
                for i, name in enumerate(motor_names):
                    obs_dict[f"{name}.pos"] = float(joint_state["pos"][i])
                obs_dict["gripper.pos"] = float(gripper_state["pos"])
        else:
            # Python serial mode — no alignment possible
            for key, motor in self.motors.items():
                self.control.refresh_motor_status(motor)
                if key == "gripper":
                    obs_dict[f"{key}.pos"] = map_range(
                        motor.getPosition(), self.gripper_open_pos, self.gripper_closed_pos, 0.0, 1.0)
                else:
                    obs_dict[f"{key}.pos"] = motor.getPosition()

        dt_ms = (time.perf_counter() - start) * 1e3
        logger.debug(f"{self} read state: {dt_ms:.1f}ms")
        return obs_dict

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        # The ARM must be connected, not the cameras (``is_connected`` folds them
        # in): the session-end park drives the arm home after a hub stop already
        # killed the capture daemons. A bimanual follower's inner arms own no
        # cameras, so this is what they always did.
        if not (self.bus_connected or self._rt_robot is not None):
            raise DeviceNotConnectedError(f"{self} is not connected.")

        goal_pos = {key.removesuffix(
            ".pos"): val for key, val in action.items() if key.endswith(".pos")}

        if self._rt_robot is not None:
            # RT mode: write via seqlock (~1 microsecond, thread-safe)
            motor_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
            q_des = np.array([goal_pos.get(name, 0.0) for name in motor_names], dtype=np.float64)
            self._rt_robot.command_joint_pos(q_des)
            if "gripper" in goal_pos:
                self._rt_robot.command_gripper(float(goal_pos["gripper"]))
        else:
            # Python serial mode
            for key, motor in self.motors.items():
                if key == "gripper":
                    self.control.refresh_motor_status(motor)
                    gripper_goal_pos_mapped = map_range(goal_pos[key], 0.0, 1.0, self.gripper_open_pos, self.gripper_closed_pos)
                    self.control.control_pos_force(motor, gripper_goal_pos_mapped, self.DM4310_SPEED*self.EMIT_VELOCITY_SCALE,
                                                   i_des=self.config.max_gripper_torque/self.DM4310_TORQUE_CONSTANT*self.EMIT_CURRENT_SCALE)
                else:
                    if key in self.JOINT_LIMITS:
                        goal_pos[key] = np.clip(goal_pos[key], self.JOINT_LIMITS[key][0], self.JOINT_LIMITS[key][1])

                    self.control.control_Pos_Vel(
                        motor, goal_pos[key], self.config.joint_velocity_scaling*self.DM4340_SPEED)

        return {f"{motor}.pos": val for motor, val in goal_pos.items()}

    def health_problems(self) -> list[str]:
        """Human-readable robot-health problems (``[]`` = healthy).

        Surfaces the C++ RT loop's latched failure states — motor-bus comm
        loss (loop DISABLED the motors and now drops every command), safety
        damping mode, per-motor silence — so orchestration code can abort
        loudly instead of driving a limp arm. The Python serial path has no
        equivalent health surface (its failures raise on the spot), so
        ``pos_vel`` mode always reports healthy.
        """
        if self._rt_robot is None:
            return []
        return self._rt_robot.health_problems()

    def set_accel_guard(self, enabled: bool) -> None:
        """Toggle the RT loop's acceleration guard at runtime (DAgger: bypass
        during human intervention, restore before handing back to the policy).

        The guard only exists in the rt_impedance C++ loop (see the connect-time
        warning about joint_accel_limit in pos_vel mode), so this is a no-op on
        the serial path.
        """
        if self._rt_robot is None:
            logger.debug(
                "%s: set_accel_guard(%s) ignored — no RT loop in control_mode="
                "'pos_vel' (the acceleration guard only exists in the "
                "rt_impedance C++ loop).",
                self, enabled,
            )
            return
        self._rt_robot.set_accel_guard(enabled)

    def set_disable_torque_on_disconnect(self, enabled: bool) -> bool:
        """Choose at runtime whether the next ``disconnect()`` releases the motors
        (arm goes limp, free to move by hand) instead of leaving them energised
        and holding position.

        Overrides ``config.disable_torque_on_disconnect`` for this connection.
        Arm it only once the arm is verifiably parked at its rest pose — a
        released arm that isn't parked falls — which is why the config default
        stays ``False``: a crash or abort mid-session then keeps the arm held.
        Returns True when the setting will be honoured, False when it cannot be
        (not connected, or an RT extension build that predates the toggle — the
        config value applies then).
        """
        self._disable_torque_on_disconnect = bool(enabled)
        if self._rt_robot is not None:
            return self._rt_robot.set_disable_torque_on_disconnect(enabled)
        return self.bus_connected

    def _disconnect_bus(self) -> None:
        """Stop the RT loop / close the serial bus (honouring the runtime
        release-on-disconnect choice). Idempotent."""
        if self._telemetry is not None:
            # The last rows first, while the RT loop still runs.
            self._telemetry.close()
            self._telemetry = None
        if self._rt_robot is not None:
            self._rt_robot.disconnect()
            self._rt_robot = None
        elif self.control is not None:
            if self._disable_torque_on_disconnect:
                for motor in self.motors.values():
                    self.control.disable(motor)
            self.control.serial_.close()
            self.control = None
        self.bus_connected = False

    def disconnect(self):
        # ``is_connected`` folds the cameras in, and at session end a camera is
        # often already gone (SIGINT killed its capture daemon, or it died
        # mid-run). The arm must still be disconnected then — RT loop stopped,
        # motors released if the park armed it — instead of refusing and leaving
        # the loop to die with the process. Same as BiDK1Follower, which
        # disconnects its arms regardless of camera state. Raise only when
        # nothing at all is connected.
        bus_up = self.bus_connected or self._rt_robot is not None
        cams_up = [cam for cam in self.cameras.values() if cam.is_connected]
        if not bus_up and not cams_up:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        self._disconnect_bus()

        for cam in cams_up:
            cam.disconnect()

        logger.info(f"{self} disconnected.")
