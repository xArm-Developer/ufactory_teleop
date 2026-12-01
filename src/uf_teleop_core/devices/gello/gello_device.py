import logging

import numpy as np

logger = logging.getLogger('uf.gello')


class GelloDevice(object):
    """Gello 主手驱动封装（Dynamixel + GelloAgent）。

    connect() 时读取当前关节角并计算零位偏移，然后创建 GelloAgent。
    gello 相关依赖在 connect() 内延迟导入。
    """

    def __init__(self, port=None, joint_ids=(1, 2, 3, 4, 5, 6, 7),
                 joint_signs=(1, 1, 1, 1, 1, 1, 1),
                 start_joints=(0, 0, 0, np.pi / 2, 0, np.pi / 2, 0),
                 gripper_id=8, torque_joint_ids=None, baudrate=57600,
                 joint_hold_modes=None, joint_hold_current_ma=300,
                 joint_hold_drag_deg=2.0, joint_hold_drag_hz=50.0):
        if not (len(joint_ids) == len(joint_signs) == len(start_joints)):
            raise ValueError('joint_ids, joint_signs and start_joints length mismatch')
        self._port = port
        self._joint_ids = joint_ids
        self._joint_signs = joint_signs
        self._start_joints = start_joints
        self._gripper_id = gripper_id
        self._torque_joint_ids = torque_joint_ids
        self._baudrate = baudrate
        self._joint_hold_modes = joint_hold_modes
        self._joint_hold_current_ma = joint_hold_current_ma
        self._joint_hold_drag_deg = joint_hold_drag_deg
        self._joint_hold_drag_hz = joint_hold_drag_hz
        self._hold_controller = None

        self._action_dim = len(joint_ids) + (1 if gripper_id >= 0 else 0)
        self._fake_obs = dict({'joint_state': np.array([0.0] * self._action_dim)})
        self._gello_agent = None

    @property
    def connected(self) -> bool:
        return self._gello_agent is not None

    @property
    def action_dim(self) -> int:
        return self._action_dim

    @property
    def gripper_id(self) -> int:
        return self._gripper_id

    @property
    def gello_agent(self):
        return self._gello_agent

    def connect(self):
        if self._gello_agent is not None:
            return
        from gello.dynamixel.driver import DynamixelDriver
        from gello.agents.gello_agent import GelloAgent, DynamixelRobotConfig

        # 从当前 Gello 位姿自动计算关节零位偏移
        joint_ids = list(self._joint_ids)
        if self._gripper_id >= 0:
            joint_ids.append(self._gripper_id)
        driver = DynamixelDriver(joint_ids, port=self._port, baudrate=self._baudrate)
        for _ in range(10):
            driver.get_joints()  # warmup
        curr_joints = driver.get_joints()
        driver.close()

        joint_offsets = []
        for i in range(len(self._start_joints)):
            offset = curr_joints[i] - self._start_joints[i] / self._joint_signs[i]
            joint_offsets.append(offset)

        if self._gripper_id >= 0:
            gripper_config = [
                self._gripper_id,
                np.rad2deg(curr_joints[-1]) - 0.2,
                np.rad2deg(curr_joints[-1]) - 42,
            ]
        else:
            gripper_config = None

        param_dict = {
            'joint_ids': self._joint_ids,
            'joint_signs': self._joint_signs,
            'joint_offsets': joint_offsets,
            'gripper_config': gripper_config,
        }

        dynamixel_config = DynamixelRobotConfig(**param_dict)
        print(dynamixel_config)
        self._gello_agent = GelloAgent(port=self._port, dynamixel_config=dynamixel_config)

        if self._torque_joint_ids or self._joint_hold_modes is not None:
            self._setup_hold()

    def _expand_joint_hold_values(self, value, name):
        count = len(self._joint_ids)
        if isinstance(value, (list, tuple)):
            if len(value) != count:
                raise ValueError('{} needs one value or {} values'.format(name, count))
            return list(value)
        return [value] * count

    def _hold_spec(self):
        """Return (ids, modes, currents, drag_degrees) for the hold controller.

        - ``torque_joint_ids`` are always rigid.
        - ``joint_hold_modes`` (aligned with ``joint_ids``) selects compliant
          or drag holding for mapped leader joints; ``none`` leaves them free.
        """
        hold_ids = []
        modes = []
        currents = []
        drag_degs = []

        for dxl_id in (self._torque_joint_ids or []):
            if dxl_id in self._joint_ids or dxl_id == self._gripper_id:
                raise ValueError('torque_joint_ids overlap with mapped/gripper IDs: {}'.format(dxl_id))
            hold_ids.append(dxl_id)
            modes.append('rigid')
            currents.append(0)
            drag_degs.append(0.0)

        if self._joint_hold_modes is not None:
            if isinstance(self._joint_hold_modes, str):
                joint_modes = [self._joint_hold_modes] * len(self._joint_ids)
            else:
                joint_modes = list(self._joint_hold_modes)
                if len(joint_modes) != len(self._joint_ids):
                    raise ValueError('joint_hold_modes must have one mode or {} values'.format(
                        len(self._joint_ids)))
            hold_currents = self._expand_joint_hold_values(
                self._joint_hold_current_ma, 'joint_hold_current_ma')
            hold_drags = self._expand_joint_hold_values(
                self._joint_hold_drag_deg, 'joint_hold_drag_deg')
            for dxl_id, mode, current, drag in zip(
                    self._joint_ids, joint_modes, hold_currents, hold_drags):
                if mode == 'none':
                    continue
                if mode not in ('compliant', 'drag'):
                    raise ValueError(
                        'joint_hold_modes supports none/compliant/drag, got {!r}'.format(mode))
                hold_ids.append(dxl_id)
                modes.append(mode)
                currents.append(current)
                drag_degs.append(drag)

        if len(set(hold_ids)) != len(hold_ids):
            raise ValueError('duplicate hold IDs: {}'.format(hold_ids))
        return hold_ids, modes, currents, drag_degs

    def _setup_hold(self):
        from .hold import HoldController

        hold_ids, modes, currents, drag_degs = self._hold_spec()
        if not hold_ids:
            return

        driver = getattr(getattr(self._gello_agent, '_robot', None), '_driver', None)
        if driver is None:
            raise RuntimeError('Unsupported gello version: GelloAgent driver is not accessible')
        if getattr(driver, '_is_fake', False):
            logger.warning('Gello Dynamixel driver is fake; skipping hold configuration')
            return

        driver_ids = set(getattr(driver, '_ids', self._joint_ids))
        torque_overlap = set(self._torque_joint_ids or []) & driver_ids
        if torque_overlap:
            raise ValueError('torque_joint_ids overlap with mapped/gripper IDs: {}'.format(
                sorted(torque_overlap)))

        port_handler = getattr(driver, '_portHandler', None)
        packet_handler = getattr(driver, '_packetHandler', None)
        lock = getattr(driver, '_lock', None)
        if port_handler is None or packet_handler is None or lock is None:
            raise RuntimeError(
                'Unsupported gello DynamixelDriver: missing _portHandler/_packetHandler/_lock')

        self._hold_controller = HoldController(
            port_handler, packet_handler, lock, hold_ids,
            mode=modes,
            current_ma=currents,
            drag_deg=drag_degs,
            drag_hz=self._joint_hold_drag_hz,
        )
        self._hold_controller.start()

    def get_action(self):
        """返回当前动作向量 [joints..., gripper]，未连接时返回 None。"""
        if self._gello_agent is None:
            return None
        action = np.asarray(self._gello_agent.act(self._fake_obs), dtype=float).reshape(-1)
        if len(action) != self._action_dim:
            raise ValueError('Joint action length must be {}, got {}'.format(self._action_dim, len(action)))
        return action

    def close(self):
        # 保持关节的扭矩按配置保留；只停止拖动重锚线程
        if self._hold_controller is not None:
            self._hold_controller.stop()
            self._hold_controller = None
        # GelloAgent 未提供显式关闭接口，释放引用即可
        self._gello_agent = None
