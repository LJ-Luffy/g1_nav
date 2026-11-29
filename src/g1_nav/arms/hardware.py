"""Unitree Arm7 transport owned by an explicitly started test process."""
from dataclasses import replace
import time

import numpy as np
from scipy.spatial.transform import Rotation

from g1_nav.arms.motion import ArmSample, smoothstep
from g1_nav.arms.service import ArmExperiment
from g1_nav.bringup.session import CACHE


def pack(message, command, mode_machine, crc):
    message.mode_machine = mode_machine
    for i, joint in enumerate(message.motor_cmd[12:29]):
        joint.mode = 1
        joint.q = float(command.q[i])
        joint.dq = float(command.dq[i])
        joint.kp = float(command.kp[i])
        joint.kd = float(command.kd[i])
        joint.tau = float(command.tau[i])
    message.motor_cmd[29].q = command.weight
    message.crc = crc.Crc(message)
    return message


class HardwareArms:
    def __init__(self, bridge, directory):
        from cyclonedds.domain import DomainParticipant
        from cyclonedds.qos import Policy, Qos
        from cyclonedds.sub import DataReader
        from cyclonedds.topic import Topic
        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.utils.crc import CRC

        self.bridge = bridge
        self.experiment = ArmExperiment(bridge, CACHE / 'arm_demo.lock',
                                        directory, 'hardware')
        self.frame = unitree_hg_msg_dds__LowCmd_()
        self.crc = CRC()
        self.mode_machine = 5
        self.feedback = (None, -float('inf'))
        self.odom_xy = None
        self.publishing = False
        self.writer = ChannelPublisher('rt/arm_sdk', LowCmd_)
        self.writer.Init()
        # Domain 0 is already bound to the robot interface by ChannelFactoryInitialize.
        # Keep the newest state in DDS and deserialize it at the 50 Hz arm tick.
        # A Python callback on every 1 kHz state competes with the velocity RPC replies.
        self.state_participant = DomainParticipant(0)
        self.state_topic = Topic(self.state_participant, 'rt/lowstate', LowState_)
        self.reader = DataReader(self.state_participant, self.state_topic,
                                 Qos(Policy.History.KeepLast(1)))
        bridge.create_timer(.02, self.tick)

    @property
    def active(self):
        return self.experiment.active

    def sample(self, now):
        samples = self.reader.take(1)
        if samples and samples[0].sample_info.valid_data:
            self.feedback = samples[0], now
        message, received = self.feedback
        velocity = self.bridge.measured_velocity
        if now - received > .20 or velocity is None or self.odom_xy is None:
            return None
        if now - self.bridge.received['odom'] > self.bridge.config['sensor_timeout']:
            return None
        if message.mode_machine != 5 or message.mode_pr != 0 or int(message.crc) != self.crc.Crc(message):
            return None
        state = message.motor_state[:29]
        q = np.array([joint.q for joint in state])
        dq = np.array([joint.dq for joint in state])
        w, x, y, z = message.imu_state.quaternion
        if not np.all(np.isfinite(np.r_[q, dq, w, x, y, z])) or np.linalg.norm([w, x, y, z]) < .5:
            return None
        self.mode_machine = int(message.mode_machine)
        return ArmSample(q, dq, Rotation.from_quat([x, y, z, w]).as_matrix(), np.asarray(self.odom_xy), np.asarray(velocity))

    def tick(self):
        now = time.monotonic()
        sample = self.sample(now)
        reason = '等待关节、IMU 与里程计反馈' if sample is None else ''
        zero = sample is not None and np.linalg.norm(sample.velocity) < .02
        command = self.experiment.update(now, sample, zero, reason)
        if command is not None:
            message = pack(self.frame, command, self.mode_machine, self.crc)
            if not self.writer.Write(message, timeout=.07 if not self.publishing else None):
                self.experiment.interrupt('Arm SDK 指令发送失败')
            self.publishing = self.experiment.active

    def close(self):
        if self.experiment.active:
            command = self.experiment.command
            if command is not None:
                # Complete this demo's upper-body handoff before closing DDS.
                start = time.monotonic()
                ticks = max(1, round(self.experiment.config['release_seconds'] / .02))
                for i in range(ticks + 1):
                    scale = 1. - smoothstep(i / ticks)[0]
                    frame = replace(command, dq=command.dq * scale, weight=command.weight * scale)
                    self.writer.Write(pack(self.frame, frame, self.mode_machine, self.crc))
                    time.sleep(max(0., start + .02 * (i + 1) - time.monotonic()))
            self.experiment.terminal, self.experiment.message = 'interrupted', '测试进程结束'
            self.experiment.finish(publish=False)
        self.experiment.close_planner()
        self.reader = self.state_topic = self.state_participant = None
        self.writer.Close()
