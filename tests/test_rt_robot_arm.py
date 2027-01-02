"""What an arm can differ from a DK1 in reaches the loop as data (no hardware, no bus).

A DK1 must not notice any of it: its config sets none of the new fields. The compiled loop
and this code name the version of what they agree on, and a loop of another version drives
no arm: the start is refused with the command that rebuilds it, before anything is sent.
"""

import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from trlc_dk1_control import rt_robot
from trlc_dk1_control.config import DK1RobotConfig
from trlc_dk1_control.rt_robot import DEFAULT_MOTORS, LOOP_API, DK1RobotRT

# The fields of RtLoopConfig that describe an arm other than a DK1.
ARM_FIELDS = (
    "transport",
    "open_settle_ms",
    "write_joint_mode_on_start",
    "clear_errors_on_start",
    "wrap_start_position",
    "gripper_home_at_start",
    "gripper_mode_on_stop",
    "gripper_mit_at_start",
    "keep_on_after_failed_start",
    "max_start_gap_ms",
    "start_limit_slack",
    "unanswered_frame_limit",
    "require_gravity_model",
    "comm_loss_disable_retries",
    "resume_from_last_sent",
    "gravity_comp_joint_scale",
)


def _can_arm(**kw) -> DK1RobotConfig:
    motors = [dict(m) for m in DEFAULT_MOTORS]
    motors[3]["type"] = "DM4340"
    motors[3]["dq_max"] = 10.0
    return DK1RobotConfig(
        serial_port="can_follower_l",
        transport="socketcan",
        open_settle_ms=0,
        motors=motors,
        limit_buffer=0.0,
        gravity_comp_joint_scale=np.array([1.0, 1.2, 1.1, 1.1, 1.2, 1.0]),
        write_joint_mode_on_start=False,
        clear_errors_on_start=True,
        wrap_start_position=True,
        gripper_home_at_start=False,
        gripper_mode_on_stop=1,
        **kw,
    )


class _Recording:
    """An RtLoopConfig that notes every field it is given."""

    def __init__(self):
        object.__setattr__(self, "set", {})

    def __setattr__(self, name, value):
        self.set[name] = value

    def __getattr__(self, name):
        try:
            return self.set[name]
        except KeyError:
            raise AttributeError(name) from None


def _fake_native(monkeypatch, cfg_class, has_arm_fields: bool, loop_api: int | None = LOOP_API):
    class Cfg(cfg_class):
        pass

    if has_arm_fields:
        for name in ARM_FIELDS:
            setattr(Cfg, name, None)  # hasattr() says yes, as on a current build
    types = SimpleNamespace(DM4310=0, DM4310_48V=1, DM4340=2, DM4340_48V=3)
    fake = SimpleNamespace(
        RtControlLoop=object, RtLoopConfig=Cfg, MotorDescriptor=lambda: SimpleNamespace(), MotorType=types
    )
    if loop_api is not None:  # None: a build from before the number existed
        fake.LOOP_API = loop_api
    monkeypatch.setitem(__import__("sys").modules, "trlc_dk1_control._trlc_dk1_rt", fake)


def test_a_dk1_sets_none_of_the_arm_fields(monkeypatch):
    _fake_native(monkeypatch, _Recording, has_arm_fields=False)
    robot = DK1RobotRT(DK1RobotConfig(serial_port="/dev/null"))
    assert not set(ARM_FIELDS) & set(robot._rt_cfg.set)
    assert robot._rt_cfg.limit_buffer == 0.05
    assert [m.name for m in robot._rt_cfg.motors] == [m["name"] for m in DEFAULT_MOTORS]
    # No range of its own: the loop takes the motor type's.
    assert not any(hasattr(m, key) for m in robot._rt_cfg.motors for key in ("q_max", "dq_max", "tau_max"))


def test_a_described_arm_reaches_the_loop(monkeypatch):
    _fake_native(monkeypatch, _Recording, has_arm_fields=True)
    robot = DK1RobotRT(
        _can_arm(
            gripper_mit_at_start=True,
            keep_on_after_failed_start=True,
            start_limit_slack=0.1,
            unanswered_frame_limit=9,
            require_gravity_model=True,
            comm_loss_disable_retries=25,
            resume_from_last_sent=True,
        )
    )
    cfg = robot._rt_cfg.set
    assert cfg["keep_on_after_failed_start"] is True
    assert cfg["start_limit_slack"] == 0.1 and cfg["unanswered_frame_limit"] == 9
    assert cfg["require_gravity_model"] is True and cfg["comm_loss_disable_retries"] == 25
    assert cfg["resume_from_last_sent"] is True
    assert cfg["serial_port"] == "can_follower_l" and cfg["transport"] == "socketcan"
    assert cfg["open_settle_ms"] == 0 and cfg["limit_buffer"] == 0.0
    assert cfg["write_joint_mode_on_start"] is False and cfg["gripper_home_at_start"] is False
    assert cfg["clear_errors_on_start"] is True and cfg["wrap_start_position"] is True
    assert cfg["gripper_mode_on_stop"] == 1 and cfg["gripper_mit_at_start"] is True
    assert cfg["gravity_comp_joint_scale"].tolist() == [1.0, 1.2, 1.1, 1.1, 1.2, 1.0]
    joint_4 = cfg["motors"][3]
    assert joint_4.type == 2 and joint_4.dq_max == 10.0 and not hasattr(joint_4, "q_max")


def test_an_old_build_tells_an_arm_that_needs_more_to_rebuild(monkeypatch):
    _fake_native(monkeypatch, _Recording, has_arm_fields=False)
    with pytest.raises(RuntimeError, match="rt-ext-ensure"):
        DK1RobotRT(_can_arm())


@pytest.mark.parametrize("built", [None, LOOP_API - 1, LOOP_API + 1])
def test_a_build_of_another_version_drives_no_arm(monkeypatch, built):
    """Older or newer than the code, for a DK1 as for any arm: refused before a loop exists."""
    _fake_native(monkeypatch, _Recording, has_arm_fields=True, loop_api=built)
    for config in (DK1RobotConfig(serial_port="/dev/null"), _can_arm()):
        with pytest.raises(
            RuntimeError, match="does not match the code.*No motor was switched on.*automatic update.*rt-ext-ensure"
        ):
            DK1RobotRT(config)


def test_both_sides_name_the_same_version():
    """The number in the C++ source is the one this file checks for."""
    source = (Path(rt_robot.__file__).resolve().parent.parent / "csrc" / "bindings.cpp").read_text()
    stated = re.findall(r'm\.attr\("LOOP_API"\) = (\d+);', source)
    assert stated == [str(LOOP_API)]


def test_seven_motors_or_none(monkeypatch):
    _fake_native(monkeypatch, _Recording, has_arm_fields=True)
    with pytest.raises(ValueError, match="7 motors"):
        DK1RobotRT(DK1RobotConfig(serial_port="/dev/null", motors=DEFAULT_MOTORS[:6]))


def test_the_real_extension_takes_every_field():
    """Against the compiled extension, where it is built: the names and types fit."""
    native = pytest.importorskip("trlc_dk1_control._trlc_dk1_rt")
    if rt_robot.extension_loop_api() != LOOP_API:
        pytest.skip("the compiled RT extension is not of this source (make rt-ext-ensure)")
    cfg = DK1RobotRT(_can_arm(gripper_mit_at_start=True))._rt_cfg
    assert cfg.transport == "socketcan" and cfg.gripper_mode_on_stop == 1 and cfg.gripper_mit_at_start
    assert not cfg.gripper_home_at_start and not cfg.write_joint_mode_on_start
    assert np.allclose(cfg.gravity_comp_joint_scale, [1.0, 1.2, 1.1, 1.1, 1.2, 1.0])
    assert cfg.motors[3].type == native.MotorType.DM4340 and cfg.motors[3].dq_max == 10.0
    assert cfg.motors[0].dq_max == 0.0  # the motor type's own
    # A DK1 on the same build: every field at its default.
    dk1 = DK1RobotRT(DK1RobotConfig(serial_port="/dev/null"))._rt_cfg
    assert dk1.transport == "serial" and dk1.gripper_home_at_start and dk1.write_joint_mode_on_start
    assert dk1.gripper_mode_on_stop == 0 and not dk1.clear_errors_on_start and dk1.open_settle_ms == 500
    assert not dk1.keep_on_after_failed_start and not dk1.gripper_mit_at_start
    # No start check of the joints' ranges, no frame count, no second try of the switch-off
    # frames, a gravity model that does not load is a warning, and a target counts as sent
    # whether the adapter took it or not: as before.
    assert dk1.start_limit_slack < 0 and dk1.unanswered_frame_limit == 0
    assert not dk1.require_gravity_model and dk1.comm_loss_disable_retries == 0
    assert not dk1.resume_from_last_sent


class _Loop:
    """The native loop as far as the gripper calls go."""

    def __init__(self):
        self.calls = []
        self.mode = -1

    def set_gripper_range(self, open_pos, closed_pos):
        self.calls.append(("range", open_pos, closed_pos))

    def set_gripper_drive(self, drive):
        self.calls.append(("drive", drive))

    def command_gripper_mit(self, *command):
        self.calls.append(("mit", *command))

    def get_gripper_motor_state(self):
        return SimpleNamespace(pos=1.5, vel=-0.25, torque=0.4)

    def gripper_ctrl_mode(self):
        return self.mode

    def get_health(self):
        return SimpleNamespace(loop_count=77, motor_state_code=[1, 1, 1, 1, 1, 1, 0])

    def stop(self):
        self.mode = 1
        return True


def test_the_gripper_calls_reach_the_loop(monkeypatch):
    drive = SimpleNamespace(POSITION="P", REST="R", MIT="M")
    monkeypatch.setitem(
        __import__("sys").modules, "trlc_dk1_control._trlc_dk1_rt", SimpleNamespace(GripperDrive=drive)
    )
    robot = object.__new__(DK1RobotRT)
    robot._config = DK1RobotConfig()
    robot.last_gripper_ctrl_mode = -1
    robot._last_progress = None
    robot._loop = loop = _Loop()
    assert robot.get_gripper_motor_state() == {"pos": 1.5, "vel": -0.25, "torque": 0.4}
    robot.set_gripper_drive("mit")
    robot.command_gripper_mit(0, 0.25, 1.5, 3, 0)
    robot.set_gripper_range(1.2, 6.4)
    robot.set_gripper_drive("position")
    assert loop.calls == [("drive", "M"), ("mit", 0.0, 0.25, 1.5, 3.0, 0.0), ("range", 1.2, 6.4), ("drive", "P")]
    assert robot.loop_count() == 77 and robot.motor_state_codes() == [1, 1, 1, 1, 1, 1, 0]
    assert robot.gripper_ctrl_mode() == -1
    # After the stop the loop is gone, and what the motor last confirmed is still known.
    robot.disconnect()
    assert robot.gripper_ctrl_mode() == 1 and robot.last_gripper_ctrl_mode == 1
    assert robot.get_gripper_motor_state() == {"pos": 0.0, "vel": 0.0, "torque": 0.0}
    assert loop not in rt_robot._ABANDONED_LOOPS
