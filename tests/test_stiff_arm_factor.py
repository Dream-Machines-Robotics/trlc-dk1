"""Dev toggle stiff-arm: one stiffness multiplier for both arms (stiff_arm.py, second half).
No arm is involved: the RT loop is replaced by a recorder."""

import logging

import numpy as np
import pytest

from lerobot_robot_trlc_dk1 import stiff_arm as sa
from trlc_dk1_control.config import DK1RobotConfig

BASE = DK1RobotConfig()


@pytest.fixture
def connect(monkeypatch):
    """Connect the bimanual follower's two arms; returns their RT configs (left, right)."""
    bi = pytest.importorskip("lerobot_robot_trlc_dk1.bi_follower")
    from trlc_dk1_control import rt_robot

    seen = []

    class Recorder:
        def __init__(self, config):
            seen.append(config)

        def connect(self):
            pass

    monkeypatch.setattr(rt_robot, "DK1RobotRT", Recorder)
    monkeypatch.delenv("DM_TELEMETRY_DIR", raising=False)

    def _connect(toggles="", factor=None):
        monkeypatch.setenv("DM_DEV_TOGGLES", toggles)
        monkeypatch.delenv(sa.FACTOR_ENV, raising=False)
        if factor is not None:
            monkeypatch.setenv(sa.FACTOR_ENV, factor)
        seen.clear()
        robot = bi.BiDK1Follower(bi.BiDK1FollowerConfig(left_arm_port="/dev/ttyFAKE0", right_arm_port="/dev/ttyFAKE1"))
        for arm in (robot.left_arm, robot.right_arm):
            arm._connect_rt()
        return list(seen)

    return _connect


def _same(cfg):
    return all(getattr(cfg, n).tobytes() == getattr(BASE, n).tobytes()
               for n in ("arm_kp", "arm_kd", "joint_torque_limits"))


@pytest.mark.parametrize("toggles,factor", [
    ("stiff-arm", "1.00"), ("stiff-arm", None),
    ("", "3"), ("stiff-arm-x", "3"),  # toggle off: the value alone does nothing
    ("stiff-arm", "3.5"), ("stiff-arm", "nan"), ("stiff-arm", "-2"), ("stiff-arm", "x"),
])
def test_1x_off_or_a_bad_value_changes_nothing(connect, toggles, factor):
    assert [_same(c) for c in connect(toggles, factor)] == [True, True]


def test_the_factor_reaches_both_arms_equally_and_the_next_run_is_normal_again(connect, caplog):
    with caplog.at_level(logging.WARNING):
        left, right = connect("stiff-arm", "3.00")
    for cfg in (left, right):
        np.testing.assert_array_equal(cfg.arm_kp, 3 * BASE.arm_kp)  # uniform: nothing capped up to 3x
        np.testing.assert_allclose(cfg.arm_kd, [5, 5, 5, 3**0.5, 3**0.5, 3**0.5])
        np.testing.assert_array_equal(cfg.joint_torque_limits, BASE.joint_torque_limits)
        assert cfg.strong_gripper_torque_nm == 0.0 and cfg.max_gripper_torque_nm == BASE.max_gripper_torque_nm
    assert "Stiff arm x3: kp=[300, 300, 300, 60, 60, 30]" in caplog.text
    assert "damping of joint(s) 1, 2, 3 is at the motor's limit" in caplog.text
    assert "NOT uniform" not in caplog.text
    assert all(_same(c) for c in connect())  # after the run, or after one that crashed


def test_a_joint_at_the_motors_limit_is_capped_and_named(caplog):
    base_kp = [100, 200, 200, 20, 20, 10]
    g = sa.scaled_gains(3.0, base_kp, BASE.arm_kd)
    assert g.kp == (300, 500, 500, 60, 60, 30) and g.kp_capped == (2, 3)
    with caplog.at_level(logging.WARNING):
        sa.log_scaled("arm", g, base_kp)
    assert "NOT uniform: x3 asked, but the motor's limit (kp 500) is reached: joint 2 at x2.5, joint 3 at x2.5" in caplog.text
