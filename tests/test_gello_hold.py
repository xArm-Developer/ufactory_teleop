import threading
import types

import pytest

from uf_teleop_core.devices.gello import GelloDevice
from uf_teleop_core.devices.gello.hold import (
    HoldController,
    _shortest_error_ticks,
    _ticks_to_deg,
)


class _Dummy(object):
    _ids = [1, 2]


class _FakeDriver(object):
    def __init__(self, ids, fake=False, handles=True):
        self._ids = set(ids)
        self._is_fake = fake
        if handles:
            self._portHandler = object()
            self._packetHandler = object()
            self._lock = threading.Lock()


def _fake_agent(driver):
    return types.SimpleNamespace(_robot=types.SimpleNamespace(_driver=driver))


def _gello_device(torque_joint_ids, **kwargs):
    return GelloDevice(joint_ids=(1, 2), joint_signs=(1, 1),
                       start_joints=(0, 0), gripper_id=-1,
                       torque_joint_ids=torque_joint_ids, **kwargs)


def test_angle_helpers():
    assert _ticks_to_deg(1024) == pytest.approx(90.0)
    assert _shortest_error_ticks(4090, 10) == -16
    assert _shortest_error_ticks(10, 4090) == 16


def test_expand_currents():
    assert HoldController._expand_currents(_Dummy(), 300) == {1: 300, 2: 300}
    assert HoldController._expand_currents(_Dummy(), [100, 200]) == {1: 100, 2: 200}
    with pytest.raises(ValueError):
        HoldController._expand_currents(_Dummy(), [100])
    with pytest.raises(ValueError):
        HoldController._expand_currents(_Dummy(), -1)


def test_expand_per_joint_modes():
    assert HoldController._expand_modes(_Dummy(), 'rigid') == {1: 'rigid', 2: 'rigid'}
    assert HoldController._expand_modes(_Dummy(), ['rigid', 'drag']) == {1: 'rigid', 2: 'drag'}
    with pytest.raises(ValueError):
        HoldController._expand_modes(_Dummy(), ['rigid'])
    with pytest.raises(ValueError, match='invalid hold mode'):
        HoldController._expand_modes(_Dummy(), ['rigid', 'bad'])


def test_expand_per_joint_drag_degs():
    assert HoldController._expand_drag_degs(_Dummy(), 2.0) == {1: 2.0, 2: 2.0}
    assert HoldController._expand_drag_degs(_Dummy(), [1.0, 3.0]) == {1: 1.0, 2: 3.0}
    with pytest.raises(ValueError):
        HoldController._expand_drag_degs(_Dummy(), [1.0])
    with pytest.raises(ValueError, match='drag_deg'):
        HoldController._expand_drag_degs(_Dummy(), [1.0, -1.0])


def test_invalid_mode_is_rejected_before_bus_access():
    with pytest.raises(ValueError, match='invalid hold mode'):
        HoldController(None, None, None, [1], mode='bad')


def test_invalid_drag_parameters_are_rejected():
    with pytest.raises(ValueError, match='drag_deg'):
        HoldController(None, None, None, [1], mode='drag', drag_deg=-1)
    with pytest.raises(ValueError, match='drag_hz'):
        HoldController(None, None, None, [1], mode='drag', drag_hz=0)


def test_hold_spec_rigid_torque_joints():
    device = _gello_device(torque_joint_ids=[3])
    assert device._hold_spec() == ([3], ['rigid'], [0], [0.0])


def test_hold_spec_per_joint_modes():
    device = _gello_device(
        torque_joint_ids=[3],
        joint_hold_modes=('none', 'drag'),
        joint_hold_current_ma=(0, 200),
        joint_hold_drag_deg=(2.0, 3.0),
    )
    ids, modes, currents, drag_degs = device._hold_spec()
    assert ids == [3, 2]
    assert modes == ['rigid', 'drag']
    assert currents == [0, 200]
    assert drag_degs == [0.0, 3.0]


def test_hold_spec_broadcasts_scalar_values():
    device = _gello_device(
        torque_joint_ids=None,
        joint_hold_modes='compliant',
        joint_hold_current_ma=250,
        joint_hold_drag_deg=2.5,
    )
    ids, modes, currents, drag_degs = device._hold_spec()
    assert ids == [1, 2]
    assert modes == ['compliant', 'compliant']
    assert currents == [250, 250]
    assert drag_degs == [2.5, 2.5]


def test_hold_spec_rejects_bad_configuration():
    with pytest.raises(ValueError, match='joint_hold_modes'):
        _gello_device(torque_joint_ids=None, joint_hold_modes=('none',))._hold_spec()
    with pytest.raises(ValueError, match='none/compliant/drag'):
        _gello_device(torque_joint_ids=None,
                      joint_hold_modes=('rigid', 'none'))._hold_spec()
    with pytest.raises(ValueError, match='overlap'):
        _gello_device(torque_joint_ids=[1])._hold_spec()


def test_gello_hold_rejects_mapped_id_overlap():
    device = _gello_device(torque_joint_ids=[2])
    device._gello_agent = _fake_agent(_FakeDriver([1, 2]))
    with pytest.raises(ValueError, match='overlap'):
        device._setup_hold()


def test_gello_hold_skips_fake_driver():
    device = _gello_device(torque_joint_ids=[3])
    device._gello_agent = _fake_agent(_FakeDriver([1, 2], fake=True))
    device._setup_hold()
    assert device._hold_controller is None


def test_gello_hold_requires_driver_handles():
    device = _gello_device(torque_joint_ids=[3])
    device._gello_agent = _fake_agent(_FakeDriver([1, 2], handles=False))
    with pytest.raises(RuntimeError, match='_portHandler'):
        device._setup_hold()
