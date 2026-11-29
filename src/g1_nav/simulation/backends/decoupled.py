"""GR00T Balance/Walk observation contract for the 29-joint G1."""
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from g1_nav.simulation.backends.locomotion import ASSETS


NAME = 'gr00t_decoupled'
SOURCE = 'NVlabs/GR00T-WholeBodyControl'
REVISION = '1e1ec4f5f27e6c3e03048f693bd7c60cce04afda'
DEFAULT_LOWER = np.array([-.1, 0., 0., .3, -.2, 0.] * 2 + [0., 0., 0.])
ARM_HOME = np.array([.35, .18, 0., .87, 0., 0., 0., .35, -.18, 0., .87, 0., 0., 0.])
HEIGHT = .74
KP = np.array([150., 150., 150., 200., 40., 40.] * 2 + [250., 250., 250.])
KD = np.array([2., 2., 2., 4., 2., 2.] * 2 + [5., 5., 5.])


class DecoupledPolicy:
    def __init__(self, model, data, names, arm_kp, arm_kd):
        import mujoco
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.networks = {
            mode: ort.InferenceSession(str(ASSETS / NAME / f'{mode}.onnx'),
                sess_options=options, providers=['CPUExecutionProvider'])
            for mode in ('balance', 'walk')
        }
        for net in self.networks.values():
            if net.get_inputs()[0].shape[1:] != [516] or net.get_outputs()[0].shape[1:] != [15]:
                raise ValueError('GR00T 模型应为 516 维观测和 15 个腿腰目标')
        self.ids = np.arange(29)
        joints = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in names]
        if len(joints) != 29 or min(joints) < 0:
            raise ValueError('GR00T 需要完整的 G1 29 自由度关节映射')
        self.qidx = model.jnt_qposadr[joints]
        self.vidx = model.jnt_dofadr[joints]
        actuators = {int(j): i for i, (j, _) in enumerate(model.actuator_trnid)}
        self.actids = np.array([actuators[j] for j in joints])
        self.limits = model.jnt_range[joints]
        self.effort = model.actuator_ctrlrange[self.actids, 1]
        self.defaults = np.r_[DEFAULT_LOWER, np.zeros(14)]
        self.arm_home = ARM_HOME.copy()
        data.qpos[self.qidx] = self.defaults
        data.qpos[self.qidx[15:]] = self.arm_home
        self.kp = np.r_[KP, arm_kp]
        self.kd = np.r_[KD, arm_kd]
        self.targets = DEFAULT_LOWER.copy()
        self.last = np.zeros(15, dtype=np.float32)
        self.history = deque(np.zeros((6, 86), dtype=np.float32), maxlen=6)
        self.steps = 0
        self.mode = 'balance'

    def step(self, data, command):
        # The original 6 frames include measured arm angles and rates.
        # Keep small nonzero Nav2 corrections in Walk, down to the stopped
        # threshold, instead of interpreting them as a request to stand.
        self.mode = 'walk' if np.linalg.norm(command) >= .005 else 'balance'
        velocity = command if self.mode == 'walk' else np.zeros(3)
        gravity = Rotation.from_quat(data.qpos[[4, 5, 6, 3]]).inv().apply([0., 0., -1.])
        frame = np.r_[velocity * [2., 2., .5], HEIGHT, 0., 0., 0.,
                      data.qvel[3:6] * .5, gravity,
                      data.qpos[self.qidx] - self.defaults, data.qvel[self.vidx] * .05, self.last]
        self.history.append(frame.astype(np.float32))
        network = self.networks[self.mode]
        self.last = network.run(None, {network.get_inputs()[0].name: np.concatenate(self.history)[None]})[0][0]
        if not np.all(np.isfinite(self.last)):
            raise RuntimeError('GR00T 策略输出无效')
        self.targets = np.clip(DEFAULT_LOWER + .25 * self.last, *self.limits[:15].T)
        self.steps += 1

    def torque(self, data, command=None):
        q = data.qpos[self.qidx]
        dq = data.qvel[self.vidx]
        lower = self.kp[:15] * (self.targets - q[:15]) - self.kd[:15] * dq[:15]
        rest = self.kp[15:] * (self.arm_home - q[15:]) - self.kd[15:] * dq[15:]
        torque = np.r_[lower, rest]
        if command is not None:
            target = (command.kp * (command.q - q[12:]) + command.kd * (command.dq - dq[12:])
                      + command.tau)
            torque[12:] += command.weight * (target - torque[12:])
        data.ctrl[self.actids] = np.clip(torque, -self.effort, self.effort)
