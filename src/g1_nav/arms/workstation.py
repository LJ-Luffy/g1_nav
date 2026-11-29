"""Hand paths for empty-handed workstation rehearsals."""
import numpy as np
from scipy.spatial.transform import Rotation


WORKSTATION_DEFAULTS = {
    'dual_grasp': dict(pick_xyz=[.39, -.025, .135], place_xyz=[.435, .055, .135],
                       width_m=.28, lift_m=.08),
    'hand_over': dict(center_xyz=[.37, 0., .21], grip_spacing_m=.16),
    'pipette': dict(points_xyz=[[.40, -.275, .135], [.40, -.225, .135], [.40, -.175, .135]],
                    lift_m=.065),
}


def pause(trajectory, phase, seconds):
    pose = trajectory.segments[-1].end
    trajectory.add(phase, pose, pose, seconds)


def open_arms(trajectory, model):
    pose = trajectory.home.copy()
    pose[[1, 8]] += [.22, -.22]
    pose = np.clip(pose, model.lower, model.upper)
    trajectory.move('open_arms', trajectory.home, pose, .25)
    return pose


def stow(trajectory, open_pose):
    trajectory.move('return', trajectory.segments[-1].end, open_pose, .6)
    trajectory.return_home(open_pose, 1., proportion=.25)


def dual_grasp(trajectory, model, level):
    settings = trajectory.config['dual_grasp']
    pick = np.asarray(settings['pick_xyz'])
    place = np.asarray(settings['place_xyz'])
    lift = np.array([0., 0., settings['lift_m']])
    back = np.array([.16, 0., 0.])
    half_width = .5 * settings['width_m']

    def move(phase, center, opening, seconds, pitch=0., joint_space=False):
        poses = [(center + [0., sign * opening, 0.],
                  Rotation.from_euler('xyz', [sign * 75., pitch, 0.], degrees=True).as_matrix())
                 for sign in (1., -1.)]
        trajectory.grip_move(model, phase, level, poses, seconds, joint_space=joint_space)

    opened = half_width + .055
    open_pose = open_arms(trajectory, model)
    move('box_ready', pick + lift - back, opened, 2.0, pitch=-35., joint_space=True)
    ready = trajectory.segments[-1].end
    move('box_approach', pick + lift, opened, 1.3)
    move('box_lower', pick, opened, .8)
    move('box_close', pick, half_width, .8)
    pause(trajectory, 'box_grasp', .4)
    move('box_lift', pick + lift, half_width, 1.0)
    move('box_carry', place + lift, half_width, 1.5)
    move('box_lower', place, half_width, .8)
    pause(trajectory, 'box_place', .4)
    move('box_open', place, opened, .8)
    move('withdraw', place + lift, opened, 1.0)
    path = trajectory.connect_grip(model, trajectory.segments[-1].end, ready, (0, 1), samples=9)
    trajectory.curved_move('backoff', path, 1.3)
    stow(trajectory, open_pose)


def hand_over(trajectory, model, level):
    settings = trajectory.config['hand_over']
    center = np.asarray(settings['center_xyz'])
    half_spacing = .5 * settings['grip_spacing_m']
    left_rotation, right_rotation = [Rotation.from_euler('xyz', [sign * 45., -12., -sign * 12.],
                                                        degrees=True).as_matrix() for sign in (1., -1.)]
    left_grip = (center + [0., half_spacing, 0.], left_rotation)
    right_grip = (center - [0., half_spacing, 0.], right_rotation)
    right_ready = (center + [-.15, -.23, -.025], right_rotation)
    left_ready = (center + [-.15, .23, -.025], left_rotation)
    left_near = (center + [-.045, half_spacing + .060, .015], left_rotation)
    right_clear = (center + [-.045, -half_spacing - .060, .015], right_rotation)
    left_carry = (center + [-.105, .24, .055], left_rotation)

    open_pose = open_arms(trajectory, model)
    trajectory.grip_move(model, 'offer_prepare', level, (left_ready, right_ready), 2., joint_space=True)
    trajectory.grip_move(model, 'offer', level, (left_near, right_grip), 1.4)
    trajectory.grip_move(model, 'receive', level, (left_grip, None), .85)
    pause(trajectory, 'handoff', .6)
    trajectory.grip_move(model, 'clear_right', level, (None, right_clear), .85)
    trajectory.grip_move(model, 'carry_left', level, (left_carry, right_ready), 1.4)
    stow(trajectory, open_pose)


def pipette(trajectory, model, level):
    settings = trajectory.config['pipette']
    points = np.asarray(settings['points_xyz'])
    lift = np.array([0., 0., settings['lift_m']])
    left_rotation = Rotation.from_euler('xyz', [20., -12., 0.], degrees=True).as_matrix()
    right_rotation = Rotation.from_euler('xyz', [-35., 43., 0.], degrees=True).as_matrix()
    right_ready = (points[0] + lift + [-.145, 0., .015], right_rotation)
    left_ready = (np.array([.235, .25, .185]), left_rotation)
    open_pose = open_arms(trajectory, model)
    trajectory.grip_move(model, 'sample_ready', level, (left_ready, right_ready), 2., joint_space=True)
    ready = trajectory.segments[-1].end
    for point in points:
        hover = (point + lift, right_rotation)
        trajectory.grip_move(model, 'sample_align', level, (None, hover), .8)
        trajectory.grip_move(model, 'sample_down', level, (None, (point, right_rotation)), .65)
        down = trajectory.segments[-1]
        pause(trajectory, 'sample_pause', .35)
        trajectory.retreat('sample_up', down.curve, 1., 0., 1.)
    path = trajectory.connect_grip(model, trajectory.segments[-1].end, ready, samples=9)
    trajectory.curved_move('backoff', path, 1.2)
    stow(trajectory, open_pose)


WORKSTATION_DEMOS = {'dual_grasp': dual_grasp, 'hand_over': hand_over, 'pipette': pipette}
