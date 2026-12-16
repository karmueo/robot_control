"""测试实际反馈、双向限速、运行时调速、反向、堵转及恢复时的夹爪运动约束。"""

import math

import pytest

from unitree_gripper.control import (
    DEFAULT_SPEED_RAD_S,
    MAX_SPEED_RAD_S,
    GripperControl,
    rad_to_ratio,
    ratio_to_rad,
)


def test_endpoint_mapping_and_invalid_command():
    assert ratio_to_rad(0.0, 0.02, 5.0) == pytest.approx(0.02)
    assert ratio_to_rad(1.0, 0.02, 5.0) == pytest.approx(5.0)
    assert rad_to_ratio(0.02, 0.02, 5.0) == pytest.approx(0.0)
    assert rad_to_ratio(5.0, 0.02, 5.0) == pytest.approx(1.0)
    assert rad_to_ratio(10.0, 0.02, 5.0) == pytest.approx(1.0)
    controller = GripperControl()
    assert controller.targets == {"left": 1.0, "right": 1.0}
    assert controller.max_speed_rad_s == pytest.approx(DEFAULT_SPEED_RAD_S)
    for value in (-0.1, 1.1, math.nan, math.inf, -math.inf):
        assert not controller.set_target(value)
        assert controller.targets == {"left": 1.0, "right": 1.0}
    assert controller.set_target(0.5)


def test_first_feedback_starts_from_actual_and_is_speed_limited():
    controller = GripperControl()
    assert controller.next_commands(10.0, 0.02) == {}
    assert controller.current_ratio(10.0) is None
    assert controller.update_feedback("left", 0.02, 10.0)
    commands = controller.next_commands(10.0, 0.02)
    assert commands == {"left": pytest.approx(0.14)}
    assert controller.current_ratio(10.0) == pytest.approx(0.0)


def test_feedback_snapshot_age_bounds():
    controller = GripperControl(feedback_timeout_s=0.5)
    for timestamp in (9.49, 10.01, math.nan, math.inf):
        assert not controller.update_feedback("left", 1.0, timestamp, now=10.0)
        assert not controller.has_fresh_feedback("left", 10.0)
    assert controller.update_feedback("left", 1.0, 9.5, now=10.0)
    assert controller.has_fresh_feedback("left", 10.0)
    assert not controller.has_fresh_feedback("left", 10.01)


def test_hold_error_limits_stalled_motor_both_directions():
    # 张开堵转：指令领先实测最多 +0.30 rad
    controller = GripperControl(target_ratio=1.0)
    controller.update_feedback("left", 0.02, 10.0)
    for tick in range(1, 8):
        commands = controller.next_commands(10.0 + tick * 0.02, 0.02)
        assert commands["left"] <= 0.02 + 0.30 + 1e-9
    assert commands["left"] == pytest.approx(0.32)

    # 闭合堵转：指令落后实测最多 -0.30 rad
    closing = GripperControl(target_ratio=0.0)
    closing.update_feedback("left", 4.0, 10.0)
    for tick in range(1, 8):
        commands = closing.next_commands(10.0 + tick * 0.02, 0.02)
        assert commands["left"] >= 4.0 - 0.30 - 1e-9
    assert commands["left"] == pytest.approx(3.70)


def test_only_fresh_sides_contribute_to_command_and_state():
    controller = GripperControl()
    controller.update_feedback("left", 0.02, 10.0)
    controller.update_feedback("right", 5.0, 10.0)
    assert controller.current_ratio(10.0) == pytest.approx(0.5)
    assert set(controller.next_commands(10.0, 0.02)) == {"left", "right"}
    controller.update_feedback("right", 5.0, 10.4)
    controller.update_feedback("right", 5.0, 10.6)
    assert set(controller.next_commands(10.6, 0.02)) == {"right"}
    assert controller.current_ratio(10.6) == pytest.approx(1.0)
    assert controller.next_commands(11.2, 0.02) == {}
    assert controller.current_ratio(11.2) is None
    controller.update_feedback("left", 1.0, 11.3)
    assert controller.next_commands(11.3, 0.02) == {}
    assert not controller.set_target(1.0, side="right", now=11.3)
    assert controller.set_target(1.0, side="left", now=11.3)
    assert controller.next_commands(11.3, 0.02)["left"] == pytest.approx(1.12)


def test_invalid_feedback_is_ignored():
    controller = GripperControl()
    assert not controller.update_feedback("left", math.nan, 1.0)
    assert not controller.update_feedback("unknown", 2.0, 1.0)
    assert controller.next_commands(1.0, 0.02) == {}


@pytest.mark.parametrize("bad_speed", [0.0, -1.0, 27.01, math.nan, math.inf, -math.inf, True])
def test_speed_validation_bounds(bad_speed):
    with pytest.raises(ValueError):
        GripperControl(max_speed_rad_s=bad_speed)

    controller = GripperControl(max_speed_rad_s=MAX_SPEED_RAD_S, target_ratio=0.5)
    assert controller.max_speed_rad_s == pytest.approx(27.0)
    assert not controller.set_max_speed(bad_speed)
    assert controller.max_speed_rad_s == pytest.approx(27.0)
    assert controller.targets == {"left": 0.5, "right": 0.5}


def test_bidirectional_speed_step_reversal_and_target_truncation():
    """20 ms 周期下 2.0 rad/s 的双向步长应为 ±0.04 rad，支持反向和临近目标截断。"""
    controller = GripperControl(sides=("left",), max_speed_rad_s=2.0, target_ratio=1.0)
    t = 1.0
    controller.update_feedback("left", 1.0, t)

    # 张开方向：+0.04 rad/tick
    cmd1 = controller.next_commands(t, 0.02)["left"]
    assert cmd1 == pytest.approx(1.04)
    t += 0.02
    controller.update_feedback("left", cmd1, t)
    cmd2 = controller.next_commands(t, 0.02)["left"]
    assert cmd2 == pytest.approx(1.08)

    # 运动中立即反向（目标改到 0.0 -> 0.02 rad）：-0.04 rad/tick
    assert controller.set_target(0.0)
    t += 0.02
    controller.update_feedback("left", cmd2, t)
    cmd3 = controller.next_commands(t, 0.02)["left"]
    assert cmd3 == pytest.approx(1.04)
    t += 0.02
    controller.update_feedback("left", cmd3, t)
    cmd4 = controller.next_commands(t, 0.02)["left"]
    assert cmd4 == pytest.approx(1.00)

    # 临近目标截断（张开与闭合都不越过目标）
    assert controller.set_target((1.015 - 0.02) / (5.0 - 0.02))
    t += 0.02
    controller.update_feedback("left", cmd4, t)
    cmd_open_clamp = controller.next_commands(t, 0.02)["left"]
    assert cmd_open_clamp == pytest.approx(1.015)

    assert controller.set_target((1.005 - 0.02) / (5.0 - 0.02))
    t += 0.02
    controller.update_feedback("left", cmd_open_clamp, t)
    cmd_close_clamp = controller.next_commands(t, 0.02)["left"]
    assert cmd_close_clamp == pytest.approx(1.005)
