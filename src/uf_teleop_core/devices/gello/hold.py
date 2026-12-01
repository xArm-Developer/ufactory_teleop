"""Dynamixel hold controller for Gello's unmapped joints.

This module shares the serial port / packet handler / lock owned by the
``DynamixelDriver`` inside ``GelloAgent``. It configures the hold joints in
one of three modes:

- ``rigid``:     Operating Mode 3 (Position Control), Goal Position = present.
- ``compliant``: Operating Mode 5 (Current-based Position Control) with Goal
                 Current; the joint can be back-driven and springs back.
- ``drag``:      Operating Mode 5 with a deadband; pushing a joint past
                 ``drag_deg`` re-anchors its goal to the present position, so
                 it stays where released.

The controller does not close the shared port. The Gello driver keeps owning
it while teleoperation is running.
"""

import logging
import threading
import time

logger = logging.getLogger('uf.gello.hold')

# X-series protocol 2.0 control table (same as the Gello driver)
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_CURRENT = 102
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132

MODE_POSITION = 3
MODE_CURRENT_BASED_POSITION = 5
TICKS_PER_REV = 4096
VALID_MODES = ('rigid', 'compliant', 'drag')


def _signed(value, bits):
    if value > (1 << (bits - 1)) - 1:
        value -= 1 << bits
    return value


def _ticks_to_deg(ticks):
    return ticks * 360.0 / TICKS_PER_REV


def _shortest_error_ticks(position, target):
    delta = position - target
    if delta > TICKS_PER_REV / 2:
        delta -= TICKS_PER_REV
    elif delta < -TICKS_PER_REV / 2:
        delta += TICKS_PER_REV
    return delta


class HoldController(object):
    """Configure and (for drag mode) maintain Gello hold joints."""

    def __init__(self, port_handler, packet_handler, lock, joint_ids, mode='rigid',
                 current_ma=300, drag_deg=2.0, drag_hz=50.0):
        if not joint_ids:
            raise ValueError('joint_ids must not be empty')
        self._port = port_handler
        self._packet = packet_handler
        self._lock = lock
        self._ids = list(joint_ids)
        self._modes = self._expand_modes(mode)
        self._drag_degs = self._expand_drag_degs(drag_deg)
        self._drag_hz = float(drag_hz)
        if self._drag_hz <= 0:
            raise ValueError('drag_hz must be > 0')
        self._currents = self._expand_currents(current_ma)
        self._goal_ticks = {}
        self._stop = threading.Event()
        self._thread = None

        # Delayed import so importing this module does not require the Gello
        # extras (dynamixel-sdk) when only the helpers are used.
        from dynamixel_sdk.group_sync_read import GroupSyncRead
        from dynamixel_sdk.group_sync_write import GroupSyncWrite
        from dynamixel_sdk.robotis_def import (
            COMM_SUCCESS,
            DXL_HIBYTE,
            DXL_HIWORD,
            DXL_LOBYTE,
            DXL_LOWORD,
        )

        self._comm_success = COMM_SUCCESS
        self._lobyte = DXL_LOBYTE
        self._hibyte = DXL_HIBYTE
        self._loword = DXL_LOWORD
        self._hiword = DXL_HIWORD

        self._group_read = GroupSyncRead(
            self._port, self._packet, ADDR_PRESENT_POSITION, 4)
        for dxl_id in self._ids:
            if not self._group_read.addParam(dxl_id):
                raise RuntimeError('Failed to add hold read param for ID {}'.format(dxl_id))
        self._group_goal_position = GroupSyncWrite(
            self._port, self._packet, ADDR_GOAL_POSITION, 4)
        self._group_goal_current = GroupSyncWrite(
            self._port, self._packet, ADDR_GOAL_CURRENT, 2)

        self._setup()

    def _expand_modes(self, mode):
        if isinstance(mode, (list, tuple)):
            if len(mode) != len(self._ids):
                raise ValueError('mode needs one value or {} values'.format(
                    len(self._ids)))
            modes = list(mode)
        else:
            modes = [mode] * len(self._ids)
        for value in modes:
            if value not in VALID_MODES:
                raise ValueError('invalid hold mode {!r}; use {}'.format(value, VALID_MODES))
        return dict(zip(self._ids, modes))

    def _expand_drag_degs(self, drag_deg):
        if isinstance(drag_deg, (list, tuple)):
            if len(drag_deg) != len(self._ids):
                raise ValueError('drag_deg needs one value or {} values'.format(
                    len(self._ids)))
            values = [float(v) for v in drag_deg]
        else:
            values = [float(drag_deg)] * len(self._ids)
        if any(v < 0 for v in values):
            raise ValueError('drag_deg must be >= 0')
        return dict(zip(self._ids, values))

    def _expand_currents(self, current_ma):
        if isinstance(current_ma, (list, tuple)):
            if len(current_ma) != len(self._ids):
                raise ValueError('current_ma needs one value or {} values'.format(
                    len(self._ids)))
            currents = [int(v) for v in current_ma]
        else:
            currents = [int(current_ma)] * len(self._ids)
        if any(v < 0 for v in currents):
            raise ValueError('current_ma must be >= 0')
        return dict(zip(self._ids, currents))

    def _write_byte(self, dxl_id, address, value, label):
        with self._lock:
            comm, error = self._packet.write1ByteTxRx(
                self._port, dxl_id, address, value)
        if comm != self._comm_success or error != 0:
            raise RuntimeError('{} failed for ID {} (comm={}, error={})'.format(
                label, dxl_id, comm, error))

    def _set_torque(self, enable):
        for dxl_id in self._ids:
            self._write_byte(dxl_id, ADDR_TORQUE_ENABLE, 1 if enable else 0,
                             'set hold torque')

    def _set_operating_modes(self):
        for dxl_id in self._ids:
            mode = MODE_POSITION if self._modes[dxl_id] == 'rigid' else MODE_CURRENT_BASED_POSITION
            self._write_byte(dxl_id, ADDR_OPERATING_MODE, mode,
                             'set hold operating mode')

    def _read_positions(self):
        with self._lock:
            comm = self._group_read.txRxPacket()
            if comm != self._comm_success:
                raise RuntimeError('hold position sync read failed (comm={})'.format(comm))
            positions = {}
            for dxl_id in self._ids:
                if not self._group_read.isAvailable(dxl_id, ADDR_PRESENT_POSITION, 4):
                    raise RuntimeError('hold ID {} did not respond'.format(dxl_id))
                positions[dxl_id] = _signed(
                    self._group_read.getData(dxl_id, ADDR_PRESENT_POSITION, 4), 32)
        return positions

    def _write_goal_positions(self, values):
        if not values:
            return
        try:
            with self._lock:
                for dxl_id, ticks in values.items():
                    param = [
                        self._lobyte(self._loword(ticks)),
                        self._hibyte(self._loword(ticks)),
                        self._lobyte(self._hiword(ticks)),
                        self._hibyte(self._hiword(ticks)),
                    ]
                    if not self._group_goal_position.addParam(dxl_id, param):
                        raise RuntimeError('Failed to add hold goal position for ID {}'.format(dxl_id))
                comm = self._group_goal_position.txPacket()
                if comm != self._comm_success:
                    raise RuntimeError('hold goal position syncwrite failed (comm={})'.format(comm))
        finally:
            self._group_goal_position.clearParam()

    def _write_goal_currents(self, values):
        if not values:
            return
        try:
            with self._lock:
                for dxl_id, current in values.items():
                    value = int(current)
                    param = [self._lobyte(value), self._hibyte(value)]
                    if not self._group_goal_current.addParam(dxl_id, param):
                        raise RuntimeError('Failed to add hold goal current for ID {}'.format(dxl_id))
                comm = self._group_goal_current.txPacket()
                if comm != self._comm_success:
                    raise RuntimeError('hold goal current syncwrite failed (comm={})'.format(comm))
        finally:
            self._group_goal_current.clearParam()

    def _setup(self):
        # Safe sequence: torque off -> modes -> prime goals -> torque on -> currents.
        self._set_torque(False)
        time.sleep(0.1)
        self._set_operating_modes()
        time.sleep(0.1)
        positions = self._read_positions()
        current_modes = {dxl_id: 0 for dxl_id, mode in self._modes.items() if mode != 'rigid'}
        if current_modes:
            self._write_goal_currents(current_modes)
        self._write_goal_positions(positions)
        time.sleep(0.05)
        self._set_torque(True)
        time.sleep(0.1)
        if current_modes:
            self._write_goal_currents(
                {dxl_id: self._currents[dxl_id] for dxl_id in current_modes})
        self._goal_ticks = dict(positions)
        logger.info('Gello hold configured: modes=%s currents=%s',
                    self._modes, self._currents)

    def start(self):
        """Start the drag re-anchor thread (no-op without drag joints)."""
        drag_ids = [dxl_id for dxl_id, mode in self._modes.items() if mode == 'drag']
        if not drag_ids or self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._drag_loop, daemon=True)
        self._thread.start()
        logger.info('Gello drag hold loop started at %.0f Hz for ids=%s (deadbands=%s)',
                    self._drag_hz, drag_ids,
                    {dxl_id: self._drag_degs[dxl_id] for dxl_id in drag_ids})

    def _drag_loop(self):
        drag_ids = [dxl_id for dxl_id, mode in self._modes.items() if mode == 'drag']
        deadbands = {
            dxl_id: int(round(self._drag_degs[dxl_id] / 360.0 * TICKS_PER_REV))
            for dxl_id in drag_ids
        }
        while not self._stop.is_set():
            try:
                positions = self._read_positions()
                changed = {}
                for dxl_id in drag_ids:
                    position = positions[dxl_id]
                    if abs(_shortest_error_ticks(position, self._goal_ticks[dxl_id])) > deadbands[dxl_id]:
                        self._goal_ticks[dxl_id] = position
                        changed[dxl_id] = position
                if changed:
                    self._write_goal_positions(changed)
            except Exception as e:
                logger.error('Gello drag hold loop stopped: %s', e)
                self._stop.set()
                break
            self._stop.wait(1.0 / self._drag_hz)

    def stop(self):
        """Stop the drag loop. Torque is intentionally left enabled."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
