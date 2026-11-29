"""Run explicit upper-body tests independently of navigation tasks."""
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import fcntl
import json
import math
import multiprocessing
import os
from pathlib import Path
from uuid import uuid4

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from g1_nav.arms.model import ArmModel
from g1_nav.arms.motion import ArmCommand, DEMOS, PHASES, TUBE_WORK_PHASES, Trajectory, grip_point, load_config
from g1_nav.arms.report import save_report
from g1_nav.bringup.session import CACHE, write_json


PREFIX = '/g1_arm_demo'
STATUS = PREFIX + '/status'
STOP_WINDOW = .8  # Optional stationary baseline for the report.
TILT_LIMIT_DEG = 15.
TRIM_TIME = .45
TRIM_LIMIT_RAD = math.radians(2.5)


class ArmExperiment:
    def __init__(self, node, lock_path, directory, mode, config=None, model=None, planner=None):
        self.node, self.lock_path, self.directory, self.mode = node, lock_path, Path(directory).resolve(), mode
        self.session_id = os.environ.get('G1_NAV_SESSION_ID')
        self.model = ArmModel() if model is None else model
        self.config = load_config() if config is None else config
        self.kp = np.r_[self.config['waist']['kp'], np.tile(self.config['kp'], 2)]
        self.kd = np.r_[self.config['waist']['kd'], np.tile(self.config['kd'], 2)]
        self.standing = deque()
        self.trajectory = None
        self.pending = None
        self.planner = planner
        self.lease = None
        self.latest = None
        self.now = 0.
        self.last_published = -math.inf
        self.reason = '等待关节和里程计反馈'
        self.phase = 'idle'
        self.result = None
        self.command = None
        self.output = None
        self.identifier = None
        self.message = ''
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(String, STATUS, qos)
        for name in DEMOS:
            node.create_service(Trigger, PREFIX + '/run/' + name,
                                lambda req, res, name=name: self.start_service(name, res))
        node.create_service(Trigger, PREFIX + '/stop', self.stop_service)

    @property
    def active(self):
        return self.pending is not None or self.trajectory is not None

    def ready_reason(self):
        if self.active:
            return '动作正在执行'
        if self.reason:
            return self.reason
        if self.latest is None:
            return '等待关节和里程计反馈'
        return ''

    def snapshot(self):
        reason = self.ready_reason()
        stop_remaining = (max(0., self.trajectory.duration - (self.now - self.segment_start))
                          if self.active and self.terminal == 'stopped' else None)
        return dict(session_id=self.session_id, ready=not reason, active=self.active,
                    reason=reason, phase=self.phase, phase_label=PHASES.get(self.phase),
                    demo=getattr(self, 'name', None), id=self.identifier,
                    metrics=getattr(self, 'metrics', None), result=self.result,
                    progress=round(self.progress, 3) if self.active else None,
                    stop_remaining_s=stop_remaining,
                    report=self.output.name if self.output else None, message=self.message)

    def publish(self):
        self.last_published = self.now
        self.publisher.publish(String(data=json.dumps(self.snapshot(), ensure_ascii=False, allow_nan=False)))

    def start_service(self, name, response):
        try:
            self.start(name)
            response.success = True
            response.message = json.dumps(dict(id=self.identifier, label=DEMOS[name]), ensure_ascii=False)
        except (ValueError, OSError, RuntimeError) as error:
            response.message = str(error)
        return response

    def start(self, name, identifier=None):
        reason = self.ready_reason()
        if reason:
            raise RuntimeError(reason)
        lease = self.lock_path.open('a')
        try:
            try:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('已有手臂测试正在运行') from None
            torso = self.model.torso_rotation(self.latest.q, self.latest.pelvis_rotation)
            if self.planner is None:
                self.planner = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'))
            pending = self.planner.submit(Trajectory, self.model, self.config, name,
                                          self.latest.q[15:].copy(), torso)
        except BaseException:
            lease.close()
            raise
        self.lease, self.pending = lease, pending
        self.identifier = identifier or uuid4().hex
        self.output = None
        self.name, self.phase, self.result = name, 'planning', None
        self.start_time = None
        self.segment_start = self.now
        self.last_row = -math.inf
        self.message = ''
        self.terminal = 'succeeded'
        self.progress = 0.
        self.arm_trim = np.zeros(14)
        self.waist_home = self.latest.q[12:15].copy()
        self.origin = self.latest.xy.copy()
        self.foot_origin = self.latest.feet.copy() if self.latest.feet is not None else None
        tilt = math.degrees(math.acos(np.clip(torso[2, 2], -1., 1.)))
        self.metrics = dict(standing_tilt_deg=max((value for _, value in self.standing), default=tilt),
                            peak_tilt_deg=0., peak_drift_cm=0., final_drift_cm=0.,
                            peak_arm_error_deg=0., peak_waist_error_deg=0.)
        self.frames = []
        self.off_floor = np.zeros(2, dtype=bool)
        self.publish()

    def stop_service(self, request, response):
        response.success = True
        if self.active:
            self.stop('stopped', '手动结束动作')
            response.message = '正在收臂并释放控制权'
        else:
            response.message = '当前没有工位动作'
        return response

    def stop(self, result, reason):
        if self.active and self.terminal == 'succeeded':
            if self.pending is not None:
                self.terminal, self.message = result, reason
                self.finish()
                return
            remaining = self.trajectory.cancel(self.now - self.segment_start)
            self.segment_start = self.now - remaining
            self.terminal, self.message = result, reason

    def interrupt(self, reason):
        if self.active and self.terminal != 'interrupted':
            if self.pending is not None:
                self.terminal, self.message = 'interrupted', reason
                self.finish()
                return
            self.trajectory.release(self.now - self.segment_start)
            self.segment_start = self.now
            self.terminal, self.message = 'interrupted', reason

    def update(self, now, sample, zero, reason=''):
        dt = now - self.now
        self.now, self.reason = now, reason
        if sample is not None:
            self.latest = sample
            torso = self.model.torso_rotation(sample.q, sample.pelvis_rotation)
            tilt = math.degrees(math.acos(np.clip(torso[2, 2], -1., 1.)))
            stopped = (zero and not reason and tilt <= TILT_LIMIT_DEG and
                       np.linalg.norm(sample.velocity[:2]) <= .02 and abs(sample.velocity[2]) <= .03)
        else:
            stopped = False
        if stopped and not self.active:
            self.standing.append((now, tilt))
            while len(self.standing) > 1 and self.standing[1][0] <= now - STOP_WINDOW:
                self.standing.popleft()
        else:
            self.standing.clear()
        if self.pending is not None:
            if self.pending.done() and sample is not None and not reason:
                pending, self.pending = self.pending, None
                try:
                    self.trajectory = pending.result()
                    self.phase = 'takeover'
                    self.waist_home = sample.q[12:15].copy()
                    self.origin = sample.xy.copy()
                except (ValueError, RuntimeError) as error:
                    self.terminal, self.message = 'interrupted', str(error)
                    self.finish()
        if self.trajectory is not None:
            if self.start_time is None:
                # IK planning can take a significant part of the takeover interval on PC2.
                self.start_time = self.segment_start = now
            if reason or sample is None or tilt > TILT_LIMIT_DEG:
                self.interrupt(reason or ('反馈中断' if sample is None else '机身倾角超过试验范围'))
            elapsed = now - self.segment_start
            q, dq, weight, self.phase = self.trajectory.sample(elapsed)
            self.progress = min(1., elapsed / self.trajectory.duration)
            feedback = self.latest
            if sample is None:
                torso = self.model.torso_rotation(feedback.q, feedback.pelvis_rotation)
            arm_tau = self.config['gravity_scale'] * self.model.gravity(feedback.q, torso)
            if sample is not None and weight == 1. and self.config['gravity_scale']:
                # Correct the residual load slowly. Fast tracking error carries
                # inertia and lag, so it contributes less to the torque trim.
                speed = np.maximum(np.abs(dq), np.abs(sample.dq[15:]))
                slow = 1. / (1. + (speed / .18)**2)
                step = -math.expm1(-min(dt, .04) / TRIM_TIME)
                self.arm_trim += step * (slow * (q - sample.q[15:]) - .15 * self.arm_trim)
                np.clip(self.arm_trim, -TRIM_LIMIT_RAD, TRIM_LIMIT_RAD, out=self.arm_trim)
            arm_tau = np.clip(arm_tau + self.kp[3:] * self.arm_trim, -self.model.effort, self.model.effort)
            waist_tau = self.config['waist']['gravity_scale'] * self.model.waist_gravity(
                feedback.q, feedback.pelvis_rotation)
            self.command = ArmCommand(np.r_[self.waist_home, q], np.r_[0., 0., 0., dq],
                                      np.r_[waist_tau, arm_tau], self.kp, self.kd, weight)
            if sample is not None and (now - self.last_row >= .049 or self.phase == 'finished'):
                self.record(sample, tilt)
            if self.phase == 'finished':
                self.finish()
        else:
            self.command = None
        if now - self.last_published >= .19:
            self.publish()
        return self.command

    def record(self, sample, tilt):
        self.last_row = self.now
        drift = 100. * float(np.linalg.norm(sample.xy - self.origin))
        errors = np.abs(np.rad2deg(self.command.q - sample.q[12:]))
        waist_error = float(np.max(errors[:3]))
        arm_error = float(np.max(errors[3:]))
        row = dict(time_s=round(self.now - self.start_time, 3), phase=self.phase,
                   tilt_deg=round(tilt, 3), drift_cm=round(drift, 3),
                   arm_error_deg=round(arm_error, 3), waist_error_deg=round(waist_error, 3),
                   weight=round(self.command.weight, 4))
        for side, label in enumerate(('left', 'right')):
            measured = grip_point(self.model, sample.q[15+7*side:22+7*side], side)
            target = grip_point(self.model, self.command.q[3+7*side:10+7*side], side)
            row[label+'_grip_error_mm'] = round(1000.*float(np.linalg.norm(measured-target)), 3)
        if self.name == 'tube_transfer':
            row['grip_error_mm'] = row['right_grip_error_mm']
        for i, name in enumerate(self.model.names[12:]):
            row[name + '_q_rad'] = round(float(sample.q[12 + i]), 5)
            row[name + '_ref_rad'] = round(float(self.command.q[i]), 5)
        if self.foot_origin is not None:
            shift = 100. * float(np.max(np.linalg.norm(sample.feet[:, :2] - self.foot_origin[:, :2], axis=1)))
            lifted = ~sample.contacts & (sample.feet[:, 2] - self.foot_origin[:, 2] > .025)
            self.metrics['foot_lifts'] = self.metrics.get('foot_lifts', 0) + int(np.count_nonzero(lifted & ~self.off_floor))
            self.off_floor = lifted
            self.metrics['peak_foot_shift_cm'] = max(self.metrics.get('peak_foot_shift_cm', 0.), shift)
            row['foot_shift_cm'] = round(shift, 3)
        self.frames.append(row)
        self.metrics.update(peak_tilt_deg=max(self.metrics['peak_tilt_deg'], tilt),
                            peak_drift_cm=max(self.metrics['peak_drift_cm'], drift), final_drift_cm=drift,
                            peak_arm_error_deg=max(self.metrics['peak_arm_error_deg'], arm_error),
                            peak_waist_error_deg=max(self.metrics['peak_waist_error_deg'], waist_error))

    def finish(self, publish=True):
        if self.pending is not None:
            self.pending.cancel()
            self.pending = None
        self.trajectory = None
        self.phase, self.result = 'finished', self.terminal
        self.metrics['duration_s'] = self.now - self.start_time if self.start_time is not None else 0.
        try:
            if self.frames:
                action = [row for row in self.frames if row['phase'] not in
                          ('takeover', 'return_hold', 'release', 'finished')]
                for side in ('left', 'right'):
                    errors = [row[side+'_grip_error_mm'] for row in action if side+'_grip_error_mm' in row]
                    if errors:
                        self.metrics[side+'_grip_error_p95_mm'] = float(np.percentile(errors, 95))
                for phase in ('hold', 'grasp', 'place', 'box_grasp', 'box_place', 'handoff', 'sample_pause'):
                    held = [row['arm_error_deg'] for row in self.frames if row['phase'] == phase]
                    if held:
                        self.metrics['hold_arm_error_deg'] = max(self.metrics.get('hold_arm_error_deg', 0.),
                                                                float(np.mean(held[-6:])))
                if self.result == 'succeeded' and self.metrics.get('hold_arm_error_deg', 0.) > 8.:
                    self.result, self.message = 'interrupted', '保持阶段关节实际位置偏离动作目标'
                if self.name == 'tube_transfer':
                    errors = [row['grip_error_mm'] for row in self.frames if row['phase'] in TUBE_WORK_PHASES]
                    if errors:
                        self.metrics['grip_error_p95_mm'] = float(np.percentile(errors, 95))
                data = dict(label=DEMOS[self.name], demo=self.name, mode=self.mode, result=self.result,
                            session_id=self.session_id, message=self.message, metrics=self.metrics, config=self.config)
                self.output = save_report(self.directory, data, self.frames)
                if self.session_id:
                    write_json(CACHE / self.session_id / 'arm_report.json', {'directory': str(self.output)})
        except OSError as error:
            self.node.get_logger().error(f'工位动作报告保存失败：{error}')
        finally:
            self.lease.close()
            self.lease = None
        if publish:
            self.publish()

    def close_planner(self):
        if self.planner is not None:
            self.planner.shutdown(wait=False, cancel_futures=True)
            self.planner = None
