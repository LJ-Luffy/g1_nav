"""Arm kinematics and upper-body gravity torques from the project's G1 URDF."""
from dataclasses import dataclass
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

from g1_nav.paths import CONFIG, SOURCE


def vector(element, key, default='0 0 0'):
    return np.fromstring(element.get(key, default) if element is not None else default, sep=' ')


@dataclass(frozen=True)
class Joint:
    position: np.ndarray
    rotation: np.ndarray
    axis: np.ndarray
    com: np.ndarray
    mass: float

    def place(self, p, R, angle):
        p = p + R @ self.position
        R = R @ self.rotation
        axis = R @ self.axis
        return p, R @ Rotation.from_rotvec(self.axis * angle).as_matrix(), axis


class ArmModel:
    def __init__(self):
        profile = yaml.safe_load((CONFIG / 'robot_models.yaml').read_text())['profiles']['g1_29dof_rev_1_0']
        self.names = [joint['name'] for joint in profile['joints']]
        root = ET.parse(SOURCE / profile['description_package'] / profile['urdf_relative_path']).getroot()
        joints = {joint.get('name'): joint for joint in root.findall('joint')}
        links = {link.get('name'): link for link in root.findall('link')}

        def make_joint(name):
            joint = joints[name]
            origin = joint.find('origin')
            inertia = links[joint.find('child').get('link')].find('inertial')
            return Joint(vector(origin, 'xyz'), Rotation.from_euler('xyz', vector(origin, 'rpy')).as_matrix(),
                         vector(joint.find('axis'), 'xyz'), vector(inertia.find('origin'), 'xyz'),
                         float(inertia.find('mass').get('value')))

        self.waist = [make_joint(name) for name in self.names[12:15]]
        self.arms = [[make_joint(name) for name in group] + [make_joint(f'{side}_hand_palm_joint')]
                     for group, side in ((self.names[15:22], 'left'), (self.names[22:29], 'right'))]
        self.torso_fixed = [make_joint(name) for name, joint in joints.items()
                            if joint.get('type') == 'fixed' and joint.find('parent').get('link') == 'torso_link'
                            and links[joint.find('child').get('link')].find('inertial') is not None]
        self.waist_effort = np.array([float(joints[name].find('limit').get('effort')) for name in self.names[12:15]])
        limits = [joints[name].find('limit') for name in self.names[15:]]
        self.lower = np.array([float(limit.get('lower')) for limit in limits])
        self.upper = np.array([float(limit.get('upper')) for limit in limits])
        self.effort = np.array([float(limit.get('effort')) for limit in limits])

    def torso_rotation(self, positions, pelvis_rotation):
        p, R = np.zeros(3), pelvis_rotation
        for joint, angle in zip(self.waist, positions[12:15]):
            p, R, _ = joint.place(p, R, angle)
        return R

    def frames(self, side, angles):
        p, R = np.zeros(3), np.eye(3)
        for joint, angle in zip(self.arms[side], np.r_[angles, 0.]):
            p, R, axis = joint.place(p, R, angle)
            yield p, R, axis, p + R @ joint.com, joint.mass

    def wrist(self, side, angles):
        p, R, *_ = list(self.frames(side, angles))[-1]
        return p, R

    def ik(self, side, position, rotation, seed, *, posture=None):
        group = slice(7 * side, 7 * (side + 1))
        low, high = self.lower[group] + .025, self.upper[group] - .025
        seed = np.clip(seed, low, high)
        posture = seed if posture is None else posture

        def error(q):
            p, R = self.wrist(side, q)
            return np.r_[p - position, .14 * Rotation.from_matrix(rotation.T @ R).as_rotvec(), .004 * (q - posture)]

        result = least_squares(error, seed, bounds=(low, high), max_nfev=80)
        residual = error(result.x)
        if np.linalg.norm(residual[:3]) > .004 or np.linalg.norm(residual[3:6]) > .005:
            raise ValueError('腕部轨迹超出当前站姿的可达范围')
        return result.x

    def gravity(self, positions, torso_rotation):
        acceleration = torso_rotation.T @ [0., 0., -9.81]
        output = []
        for side in range(2):
            chain = list(self.frames(side, positions[15 + 7 * side:22 + 7 * side]))
            origins = np.array([frame[0] for frame in chain[:7]])
            axes = np.array([frame[2] for frame in chain[:7]])
            torques = np.zeros(7)
            for i, (_, _, _, com, mass) in enumerate(chain, 1):
                torques[:i] -= np.cross(axes[:i], com - origins[:i]) @ (mass * acceleration)
            output.extend(torques)
        return np.clip(output, -self.effort, self.effort)

    def waist_gravity(self, positions, pelvis_rotation):
        p, R = np.zeros(3), pelvis_rotation
        chain = []
        for joint, angle in zip(self.waist, positions[12:15]):
            p, R, axis = joint.place(p, R, angle)
            chain.append((p, axis, p + R @ joint.com, joint.mass))

        mass = 0.
        moment = np.zeros(3)
        for joint in self.torso_fixed:
            origin, rotation, _ = joint.place(p, R, 0.)
            mass += joint.mass
            moment += joint.mass * (origin + rotation @ joint.com)
        for side in range(2):
            for _, _, _, com, link_mass in self.frames(side, positions[15 + 7 * side:22 + 7 * side]):
                mass += link_mass
                moment += link_mass * (p + R @ com)

        torques = []
        for origin, axis, com, link_mass in reversed(chain):
            mass += link_mass
            moment += link_mass * com
            torques.append(9.81 * np.cross(axis, moment - mass * origin)[2])
        return np.clip(torques[::-1], -self.waist_effort, self.waist_effort)
