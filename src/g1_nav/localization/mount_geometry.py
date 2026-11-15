"""Measured articulated LiDAR extrinsics; pure geometry, no ROS or SDK calls."""
import numpy as np
from g1_nav.configuration.common import rotation_from_rpy


def neutral_sensor_transform(urdf, profile, sensor_frame='mid360_link'):
    """Verified model's zero-joint sensor pose in the configured base frame."""
    by_child={j.find('child').get('link'):j for j in urdf.findall('joint')}
    chain=[];link=sensor_frame;seen=set()
    while link!=profile['root_frame']:
        if link in seen or link not in by_child:
            raise ValueError('雷达型号链缺失或存在环路：'+link)
        seen.add(link);joint=by_child[link];chain.append(joint)
        link=joint.find('parent').get('link')
    pose=np.eye(4)
    pose[:3,3]=profile['base_to_root_xyz']
    pose[:3,:3]=rotation_from_rpy(profile['base_to_root_rpy_deg'])
    for joint in reversed(chain):
        origin=joint.find('origin');step=np.eye(4)
        if origin is not None:
            xyz=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
            rpy=np.fromstring(origin.get('rpy','0 0 0'),sep=' ')
            if any(v.shape!=(3,) or not np.isfinite(v).all() for v in (xyz,rpy)):
                raise ValueError('雷达型号链原点无效')
            step[:3,3]=xyz;step[:3,:3]=rotation_from_rpy(np.rad2deg(rpy))
        pose=pose@step
    return pose


def sensor_world_pose(raw_position, raw_rotation, mount, offset, imu_sensor):
    """Compose FAST-LIO's camera_init->body with the measured static branches."""
    pose=np.eye(4);pose[:3,:3]=mount@raw_rotation
    pose[:3,3]=offset+mount@raw_position
    return pose@imu_sensor


def articulated_base_pose(sensor_world, measured_mount, neutral_mount, calibrated_mount):
    """Apply measured model motion to the user's calibrated neutral extrinsic.

    The model supplies articulation, not a replacement calibration. At zero
    joint displacement this is exactly the original configured transform.
    """
    effective=measured_mount@np.linalg.inv(neutral_mount)@calibrated_mount
    base=sensor_world@np.linalg.inv(effective)
    if not np.isfinite(base).all():raise ValueError('非有限的关节雷达外参')
    return base[:3,3],base[:3,:3]
