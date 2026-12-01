#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""Test rigid or compliant position hold on Dynamixel X-series servos.

Assumes the X-series (protocol 2.0) control table used by Gello, with
4096 ticks per revolution. Multiple servos on the same bus are read and
written in groups (GroupSyncRead / GroupSyncWrite).

Modes:
- rigid:     Operating Mode 3 (Position Control), Goal Position = target.
             The servos actively hold the target position.
- compliant: Operating Mode 5 (Current-based Position Control) with Goal
             Current. The position loop maintains the target, but the motor
             current (and therefore force) is limited by Goal Current, so the
             joints can be back-driven and spring back.
- drag:      Operating Mode 5 with a detent. Within +/- --drag-deg each servo
             holds its goal; if a joint is pushed past the deadband, its goal
             is re-anchored to the present position, so it stays where released
             instead of springing back.

Note: after a drag re-anchor the position error is ~0, so the resting holding
torque is near zero. Use rigid/compliant (fixed goal) if a joint must hold a
continuous gravity load.

Examples:
    # hold the current positions of all seven Gello motors with 300 mA
    python scripts/test_dynamixel_hold.py --port /dev/ttyUSB0 --current-ma 300

    # per-motor targets and current limits
    python scripts/test_dynamixel_hold.py --port /dev/ttyUSB0 \
        --positions-deg 0 0 -90 0 90 0 0 \
        --current-ma 300 300 250 250 200 200 150

    # drag with a 2 degree detent on IDs 1-7
    python scripts/test_dynamixel_hold.py --port /dev/ttyUSB0 \
        --mode drag --drag-deg 2 --current-ma 200

    # keep torque enabled after the script exits (default releases it)
    python scripts/test_dynamixel_hold.py --port /dev/ttyUSB0 --keep-torque-on-exit

Motor IDs default to 1-7 (the Gello arm); pass ``--ids`` to override.
Support the joints before running: the script releases torque on exit by
default, so gravity-loaded joints may fall.
"""

import argparse
import sys
import time

try:
    from dynamixel_sdk.group_sync_read import GroupSyncRead
    from dynamixel_sdk.group_sync_write import GroupSyncWrite
    from dynamixel_sdk.packet_handler import PacketHandler
    from dynamixel_sdk.port_handler import PortHandler
    from dynamixel_sdk.robotis_def import (
        COMM_SUCCESS,
        DXL_HIBYTE,
        DXL_HIWORD,
        DXL_LOBYTE,
        DXL_LOWORD,
    )
except ImportError:
    raise SystemExit('dynamixel_sdk is required: pip install dynamixel-sdk')

# X-series protocol 2.0 control table
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_CURRENT = 102
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_CURRENT = 126
ADDR_PRESENT_VELOCITY = 128
ADDR_PRESENT_POSITION = 132

MODE_POSITION = 3
MODE_CURRENT_BASED_POSITION = 5
TICKS_PER_REV = 4096
DEFAULT_IDS = [1, 2, 3, 4, 5, 6, 7]


def _signed(value, bits):
    if value > (1 << (bits - 1)) - 1:
        value -= 1 << bits
    return value


def _ticks_to_deg(ticks):
    return ticks * 360.0 / TICKS_PER_REV


def _deg_to_ticks(degrees):
    return int(round(degrees / 360.0 * TICKS_PER_REV)) % TICKS_PER_REV


def _shortest_error_ticks(position, target):
    delta = position - target
    if delta > TICKS_PER_REV / 2:
        delta -= TICKS_PER_REV
    elif delta < -TICKS_PER_REV / 2:
        delta += TICKS_PER_REV
    return delta


def _expand(values, count, name):
    if len(values) == 1:
        return list(values) * count
    if len(values) != count:
        raise ValueError('{} needs one value or {} values'.format(name, count))
    return list(values)


class DynamixelBus(object):
    def __init__(self, port, baudrate, ids):
        self._ids = list(ids)
        self._port = PortHandler(port)
        self._packet = PacketHandler(2.0)
        if not self._port.openPort():
            raise RuntimeError('Failed to open port {}'.format(port))
        if not self._port.setBaudRate(baudrate):
            raise RuntimeError('Failed to set baudrate {}'.format(baudrate))

        # Present Current (126,2) + Velocity (128,4) + Position (132,4)
        self._group_read = GroupSyncRead(
            self._port, self._packet, ADDR_PRESENT_CURRENT, 10)
        for dxl_id in self._ids:
            if not self._group_read.addParam(dxl_id):
                raise RuntimeError('Failed to add read param for ID {}'.format(dxl_id))
        self._group_goal_position = GroupSyncWrite(
            self._port, self._packet, ADDR_GOAL_POSITION, 4)
        self._group_goal_current = GroupSyncWrite(
            self._port, self._packet, ADDR_GOAL_CURRENT, 2)

    def close(self):
        self._port.closePort()

    def _write_byte(self, dxl_id, address, value, label):
        comm, error = self._packet.write1ByteTxRx(
            self._port, dxl_id, address, value)
        if comm != COMM_SUCCESS or error != 0:
            raise RuntimeError('{} failed for ID {} (comm={}, error={})'.format(
                label, dxl_id, comm, error))

    def set_torque(self, enable):
        for dxl_id in self._ids:
            self._write_byte(dxl_id, ADDR_TORQUE_ENABLE, 1 if enable else 0, 'set torque')

    def set_operating_mode(self, mode):
        for dxl_id in self._ids:
            self._write_byte(dxl_id, ADDR_OPERATING_MODE, mode, 'set operating mode')

    def set_goal_positions(self, values):
        for dxl_id, ticks in values.items():
            param = [
                DXL_LOBYTE(DXL_LOWORD(ticks)),
                DXL_HIBYTE(DXL_LOWORD(ticks)),
                DXL_LOBYTE(DXL_HIWORD(ticks)),
                DXL_HIBYTE(DXL_HIWORD(ticks)),
            ]
            if not self._group_goal_position.addParam(dxl_id, param):
                raise RuntimeError('Failed to add goal position for ID {}'.format(dxl_id))
        if values:
            comm = self._group_goal_position.txPacket()
            if comm != COMM_SUCCESS:
                raise RuntimeError('Goal position syncwrite failed (comm={})'.format(comm))
        self._group_goal_position.clearParam()

    def set_goal_currents(self, values):
        for dxl_id, current in values.items():
            value = int(current)
            param = [DXL_LOBYTE(value), DXL_HIBYTE(value)]
            if not self._group_goal_current.addParam(dxl_id, param):
                raise RuntimeError('Failed to add goal current for ID {}'.format(dxl_id))
        if values:
            comm = self._group_goal_current.txPacket()
            if comm != COMM_SUCCESS:
                raise RuntimeError('Goal current syncwrite failed (comm={})'.format(comm))
        self._group_goal_current.clearParam()

    def read_states(self):
        comm = self._group_read.txRxPacket()
        if comm != COMM_SUCCESS:
            raise RuntimeError('Sync read failed (comm={})'.format(comm))
        states = {}
        for dxl_id in self._ids:
            for address, length in (
                    (ADDR_PRESENT_CURRENT, 2),
                    (ADDR_PRESENT_VELOCITY, 4),
                    (ADDR_PRESENT_POSITION, 4)):
                if not self._group_read.isAvailable(dxl_id, address, length):
                    raise RuntimeError('ID {} did not respond'.format(dxl_id))
            current = _signed(self._group_read.getData(dxl_id, ADDR_PRESENT_CURRENT, 2), 16)
            velocity = _signed(self._group_read.getData(dxl_id, ADDR_PRESENT_VELOCITY, 4), 32)
            position = _signed(self._group_read.getData(dxl_id, ADDR_PRESENT_POSITION, 4), 32)
            states[dxl_id] = (position, velocity, current)
        return states


def main():
    parser = argparse.ArgumentParser(description='Test rigid/compliant hold on Dynamixel servos')
    parser.add_argument('--port', type=str, required=True,
                        help='serial port, e.g. /dev/ttyUSB0 or /dev/serial/by-id/...')
    parser.add_argument('--ids', type=int, nargs='+', default=DEFAULT_IDS,
                        help='Dynamixel IDs (default 1-7)')
    parser.add_argument('--baudrate', type=int, default=57600, help='baudrate (default 57600)')
    parser.add_argument('--mode', choices=['compliant', 'rigid', 'drag'], default='compliant',
                        help='compliant = current-based position (mode 5); rigid = position (mode 3); '
                             'drag = re-anchor goal past a deadband')
    parser.add_argument('--current-ma', type=int, nargs='+', default=[300],
                        help='Goal Current in mA; one value for all IDs or one per ID')
    parser.add_argument('--max-current-ma', type=int, default=1200,
                        help='safety limit for each --current-ma value (default 1200)')
    parser.add_argument('--positions-deg', type=float, nargs='+', default=None,
                        help='hold targets in degrees; one value for all IDs or one per ID; '
                             'default = current positions')
    parser.add_argument('--read-hz', type=float, default=5.0, help='status print rate (default 5 Hz)')
    parser.add_argument('--drag-deg', type=float, default=2.0,
                        help='drag detent deadband in degrees (default 2; 0 = always follow)')
    parser.add_argument('--drag-hz', type=float, default=50.0,
                        help='drag re-anchor loop rate (default 50 Hz)')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='run time in seconds; 0 = until Ctrl+C')
    parser.add_argument('--keep-torque-on-exit', action='store_true',
                        help='leave torque enabled when the script exits (default: disable it)')
    parser.add_argument('--current-unit-ma', type=float, default=2.69,
                        help='present-current unit in mA/LSB for display (default 2.69, XM430-W210)')
    args = parser.parse_args()

    ids = list(args.ids)
    if len(set(ids)) != len(ids):
        print('--ids contains duplicates')
        return 1
    if args.read_hz <= 0:
        print('--read-hz must be > 0')
        return 1
    if args.drag_deg < 0:
        print('--drag-deg must be >= 0')
        return 1
    if args.drag_hz <= 0:
        print('--drag-hz must be > 0')
        return 1
    try:
        currents = _expand(args.current_ma, len(ids), '--current-ma')
    except ValueError as e:
        print(e)
        return 1
    for value in currents:
        if value < 0 or value > args.max_current_ma:
            print('--current-ma values must be between 0 and {}'.format(args.max_current_ma))
            return 1

    try:
        bus = DynamixelBus(args.port, args.baudrate, ids)
    except Exception as e:
        print('Failed to open/setup bus: {}'.format(e))
        return 1

    mode = MODE_POSITION if args.mode == 'rigid' else MODE_CURRENT_BASED_POSITION
    try:
        initial = bus.read_states()
        if args.positions_deg is None:
            target_ticks = {dxl_id: initial[dxl_id][0] for dxl_id in ids}
        else:
            try:
                targets = _expand(args.positions_deg, len(ids), '--positions-deg')
            except ValueError as e:
                print(e)
                return 1
            target_ticks = {dxl_id: _deg_to_ticks(deg)
                            for dxl_id, deg in zip(ids, targets)}

        print('Motors: {}  mode: {}  current: {} mA'.format(ids, args.mode, currents))
        for dxl_id in ids:
            print('  ID {}: current={:8.2f} deg  target={:8.2f} deg'.format(
                dxl_id, _ticks_to_deg(initial[dxl_id][0]), _ticks_to_deg(target_ticks[dxl_id])))

        # Safe sequence: disable torque -> change mode -> prime goals -> enable torque.
        bus.set_torque(False)
        time.sleep(0.1)
        bus.set_operating_mode(mode)
        time.sleep(0.1)
        if mode == MODE_CURRENT_BASED_POSITION:
            bus.set_goal_currents({dxl_id: 0 for dxl_id in ids})
        bus.set_goal_positions(target_ticks)
        time.sleep(0.05)
        bus.set_torque(True)
        time.sleep(0.1)
        if mode == MODE_CURRENT_BASED_POSITION:
            bus.set_goal_currents(dict(zip(ids, currents)))

        if args.mode == 'drag':
            print('Drag mode: deadband +/-{:.2f} deg at {:.0f} Hz; push past it to re-anchor.'.format(
                args.drag_deg, args.drag_hz))
        else:
            print('Holding. Move the joints by hand to feel the compliance. Ctrl+C to stop.')

        start = time.monotonic()
        deadband_ticks = int(round(args.drag_deg / 360.0 * TICKS_PER_REV))
        next_print = 0.0
        last_reanchor_print = {dxl_id: 0.0 for dxl_id in ids}
        try:
            while True:
                now = time.monotonic()
                states = bus.read_states()

                if args.mode == 'drag':
                    changed = {}
                    for dxl_id in ids:
                        position = states[dxl_id][0]
                        error = _shortest_error_ticks(position, target_ticks[dxl_id])
                        if abs(error) > deadband_ticks:
                            target_ticks[dxl_id] = position
                            changed[dxl_id] = position
                            if now - last_reanchor_print[dxl_id] >= 0.5:
                                print('  ID {} re-anchored at {:.2f} deg'.format(
                                    dxl_id, _ticks_to_deg(position)))
                                last_reanchor_print[dxl_id] = now
                    if changed:
                        bus.set_goal_positions(changed)

                if now >= next_print:
                    for dxl_id in ids:
                        position, velocity, current = states[dxl_id]
                        error_deg = _ticks_to_deg(
                            _shortest_error_ticks(position, target_ticks[dxl_id]))
                        print('ID {}  pos={:8.2f} deg  goal={:8.2f} deg  err={:7.2f} deg  '
                              'current={:5d} (~{:4.0f} mA)  vel={:7.1f} deg/s'.format(
                                  dxl_id, _ticks_to_deg(position),
                                  _ticks_to_deg(target_ticks[dxl_id]), error_deg,
                                  current, current * args.current_unit_ma,
                                  velocity * 0.229 * 6.0))
                    next_print = now + 1.0 / args.read_hz

                if args.duration > 0 and now - start >= args.duration:
                    break
                time.sleep(1.0 / (args.drag_hz if args.mode == 'drag' else args.read_hz))
        except KeyboardInterrupt:
            print('\nStopped.')
        except Exception as e:
            print('Error: {}'.format(e))
            return 1
    finally:
        if not args.keep_torque_on_exit:
            try:
                bus.set_torque(False)
                print('Torque disabled.')
            except Exception as e:
                print('Failed to disable torque: {}'.format(e))
        bus.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
