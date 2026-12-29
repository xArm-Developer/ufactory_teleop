import importlib.util
import math
from pathlib import Path
from unittest.mock import MagicMock, call

import pytest

from uf_teleop_core.config import load_config
from uf_teleop_core.teleop import XboxTeleopDevice

pytest.importorskip('xarm')
from uf_teleop_core.robot import uf_robot  # noqa: E402

ENTRY = Path(__file__).resolve().parents[1] / 'xbox_teleop' / 'uf_robot_xbox_teleop.py'


@pytest.fixture
def make(monkeypatch):
    monkeypatch.setattr(uf_robot.time, 'sleep', lambda _: None)

    def _make(gripper_type=20, **config):
        arm = MagicMock(connected=True, error_code=0, state=2)
        arm.get_err_warn_code.return_value = (0, [0, 0])
        arm.config_tgpio_reset_when_stop.return_value = 0
        arm.set_tgpio_digital.return_value = 0
        monkeypatch.setattr(uf_robot, 'XArmAPI', lambda ip: arm)
        return uf_robot.UFRobot(uf_robot.UFRobotConfig(gripper_type=gripper_type, **config)), arm

    return _make


def _values(arm):
    return [c.args for c in arm.set_tgpio_digital.call_args_list]


def _load_entry():
    spec = importlib.util.spec_from_file_location('xbox_entry', ENTRY)
    entry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(entry)
    return entry


def test_startup_keeps_output_on_stop_then_opens(make):
    _, arm = make()
    names = [c[0] for c in arm.mock_calls]
    assert names.index('config_tgpio_reset_when_stop') < names.index('set_tgpio_digital')
    arm.config_tgpio_reset_when_stop.assert_called_once_with(False)
    assert _values(arm) == [(1, 0)]


def test_toggle_retries_a_refused_command(make):
    robot, arm = make()
    arm.set_tgpio_digital.reset_mock()
    arm.set_tgpio_digital.side_effect = [-2, 0, 0]
    for _ in range(3):
        robot.toggle_digital_gripper()
    assert _values(arm) == [(1, 1), (1, 1), (1, 0)]


def test_toggle_rearms_a_stopped_arm_and_respects_errors(make):
    robot, arm = make()
    arm.reset_mock()
    arm.state = 4
    robot.toggle_digital_gripper()
    assert arm.mock_calls == [call.set_state(0), call.set_tgpio_digital(1, 1, sync=False)]
    arm.reset_mock()
    arm.error_code = 24
    robot.toggle_digital_gripper()
    assert arm.mock_calls == []


def test_other_gripper_types_ignore_lb(make):
    robot, arm = make(gripper_type=0)
    robot.toggle_digital_gripper()
    arm.set_tgpio_digital.assert_not_called()


def test_lb_toggles_once_per_press():
    entry = _load_entry()
    teleop = entry.UFRobotTeleop.__new__(entry.UFRobotTeleop)
    teleop.robot, teleop._lb_pressed = MagicMock(), False
    for lb in (0, 1, 1, 0, 1):
        teleop._update_gripper({'LB': lb})
    assert teleop.robot.toggle_digital_gripper.call_count == 2


def test_frida_home_is_table_stare_and_default_is_unchanged():
    entry = _load_entry()
    teleop = entry.UFRobotTeleop.__new__(entry.UFRobotTeleop)
    teleop.arm = MagicMock()
    config = load_config(ENTRY.parent / 'config' / 'frida_xbox_teleop.yaml')
    teleop.config = entry.XBoxTeleopConfig(**config['TeleoperatorConfig'])
    teleop._go_home()
    sent = teleop.arm.set_servo_angle.call_args.kwargs
    assert sent['is_radian'] is True
    assert [math.degrees(v) for v in sent['angle']] == pytest.approx([-90, -80, -70, 0, 50, 45])
    assert math.degrees(sent['speed']) == pytest.approx(45)
    teleop.arm.move_gohome.assert_not_called()

    teleop.config = entry.XBoxTeleopConfig()
    teleop._go_home()
    teleop.arm.move_gohome.assert_called_once_with(speed=45)


def test_frida_starts_at_home_with_joint_motion_only(make):
    config = load_config(ENTRY.parent / 'config' / 'frida_xbox_teleop.yaml')
    assert config['RobotConfig']['start_joints'] == config['TeleoperatorConfig']['home_joints']
    _, arm = make(**config['RobotConfig'])
    assert arm.set_servo_angle.call_args.kwargs['angle'] == config['TeleoperatorConfig']['home_joints']
    arm.set_position.assert_not_called()


def test_frida_stick_forward_is_minus_y_and_right_is_minus_x():
    config = load_config(ENTRY.parent / 'config' / 'frida_xbox_teleop.yaml')['TeleoperatorConfig']
    device = XboxTeleopDevice(max_distances=config['max_distances'], direction=config['direction'])
    device._xbox = xbox = MagicMock(connected=True)
    for item in (*(getattr(xbox.axes, a) for a in ('X', 'Y', 'Z', 'RX', 'RY', 'RZ')),
                 *(getattr(xbox.buttons, b) for b in ('START', 'SELECT', 'A', 'B', 'X', 'Y', 'LB')),
                 xbox.direction.X, xbox.direction.Y):
        item.value = 0
    xbox.axes.Y.value = 1  # forward
    assert list(device.get_data().delta[:3]) == [0, -500, 0]
    xbox.axes.Y.value, xbox.axes.X.value = 0, 1  # right
    assert list(device.get_data().delta[:3]) == [-500, 0, 0]
