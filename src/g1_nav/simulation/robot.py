"""仿真机器人、雷达、IMU及采样参数。"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from g1_nav.simulation.maps import pose_matrix
from g1_nav.configuration.common import sensor_in_base
from ament_index_python.packages import get_package_share_directory

# MID-360 nominal geometry/rate, not an optical non-repetitive scan emulator.
# Balance horizontal and vertical sampling: sparse 16-ring scans produced
# nearly collinear five-neighbour floor patches in FAST-LIO. 128x32 retains
# the same 204,800 rays/s while supporting local surface normals.
# 5 real-time GPU packets form one Livox scan; no invented per-point timestamps.
SENSOR_MODEL = dict(horizontal_samples=128, vertical_samples=32, packet_rate=50,
                    packets_per_scan=5, vertical_min_deg=-7., vertical_max_deg=52.,
                    imu_rate=200, range_sigma_m=.01,
                    gyro_sigma_rps=.001, accel_sigma_mps2=.01)

def child(parent, tag, text=None, **attrs):
    result = ET.SubElement(parent, tag, attrs)
    if text is not None:
        result.text = str(text)
    return result

def matrix_pose(matrix):
    r = matrix[:3, :3]
    # All our URDF origins have ordinary, non-singular RPY rotations.
    return ' '.join(f'{x:.10g}' for x in [*matrix[:3, 3],
        math.atan2(r[2, 1], r[2, 2]), math.asin(float(np.clip(-r[2, 0], -1, 1))),
        math.atan2(r[1, 0], r[0, 0])])

def make_robot(world, hardware, profile, urdf, share, scene, raw_range):
    """矩形刚体负责底座物理；外观网格由显示插件按关节正运动学更新。"""
    model = child(world, 'model', name='g1')
    child(model, 'pose', '{} {} 0 0 0 {}'.format(*scene['start']))
    child(model, 'self_collide', 'false')
    link = child(model, 'link', name='base_footprint')
    child(link, 'gravity', 'false')
    inertial = child(link, 'inertial')
    child(inertial, 'pose', '0 0 0.7 0 0 0')
    child(inertial, 'mass', 35)
    inertia = child(inertial, 'inertia')
    for key, value in dict(ixx=5, iyy=5, izz=2, ixy=0, ixz=0, iyz=0).items():
        child(inertia, key, value)
    collision = child(link, 'collision', name='walking_body')
    child(collision, 'pose', '0 0 0.7 0 0 0')
    child(child(child(collision, 'geometry'), 'box'), 'size',
          f'{hardware["robot_length"]} {hardware["robot_width"]} 1.35')
    contact_sensor=child(link,'sensor',name='body_contact',type='contact')
    contact=child(contact_sensor,'contact');child(contact,'collision','walking_body')
    child(contact,'topic','/simulation/contacts');child(contact_sensor,'always_on','true')
    child(contact_sensor,'update_rate',50)
    # Flatten the verified URDF at zero joint positions. The TF model uses the
    # same transforms. No joint effort controllers / biped balance are simulated.
    tree = ET.fromstring(urdf)
    colors = {m.get('name'): m.find('color').get('rgba') for m in tree.findall('material')
              if m.find('color') is not None}
    frames = {profile['root_frame']: pose_matrix(' '.join(map(str, [
        *profile['base_to_root_xyz'], *np.deg2rad(profile['base_to_root_rpy_deg'])])))}
    pending = list(tree.findall('joint'))
    while pending:
        progress = False
        for joint in pending[:]:
            parent = joint.find('parent').get('link')
            if parent not in frames:
                continue
            origin = joint.find('origin')
            xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
            rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
            frames[joint.find('child').get('link')] = frames[parent] @ pose_matrix(xyz+' '+rpy)
            pending.remove(joint)
            progress = True
        if not progress:
            raise ValueError('G1 URDF 关节树不连通')
    for part in tree.findall('link'):
        for index, visual in enumerate(part.findall('visual')):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            origin = visual.find('origin')
            local = pose_matrix((origin.get('xyz', '0 0 0')+' '+origin.get('rpy', '0 0 0'))
                                if origin is not None else None)
            vis = child(link, 'visual', name=part.get('name')+f'_{index}')
            # The Gazebo meshes are display-only and updated asynchronously
            # through a transport topic. Exclude ONLY these own meshes from
            # GPU rays, rather than treating delayed animated legs as obstacles
            # or clearing a blind area around the robot. External visuals keep
            # their normal flags and remain detectable at every distance.
            child(vis, 'visibility_flags', 2)
            child(vis, 'pose', matrix_pose(frames[part.get('name')] @ local))
            geometry = child(child(vis, 'geometry'), 'mesh')
            filename = mesh.get('filename')
            if filename.startswith('package://'):
                package, relative = filename[10:].split('/', 1)
                path = Path(get_package_share_directory(package)) / relative
            else:
                path = share / filename
            child(geometry, 'uri', path.resolve().as_uri())
            child(geometry, 'scale', mesh.get('scale', '1 1 1'))
            material = child(vis, 'material')
            color = visual.find('material/color')
            reference = visual.find('material')
            rgba = color.get('rgba') if color is not None else colors.get(
                reference.get('name') if reference is not None else '', '0.55 0.57 0.59 1')
            child(material, 'ambient', rgba)
            child(material, 'diffuse', rgba)
    walking = child(model, 'plugin', filename='libg1_sim_visuals.so', name='g1_simulation::WalkingVisuals')
    for visual in link.findall('visual'):
        child(walking, 'visual_name', visual.get('name'))
    rotation, translation = sensor_in_base(hardware)
    sensor = child(link, 'sensor', name='lidar', type='gpu_lidar')
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = rotation, translation
    child(sensor, 'pose', matrix_pose(transform))
    child(sensor, 'always_on', 'true')
    child(sensor, 'update_rate', SENSOR_MODEL['packet_rate'])
    child(sensor, 'topic', '/simulation/lidar')
    child(sensor, 'visualize', 'false')
    lidar = child(sensor, 'lidar')
    child(lidar, 'visibility_mask', 4294967293)  # All bits except own-mesh bit 2.
    scan = child(lidar, 'scan')
    # Each packet stays below 200 KiB. 128*32*50 ~= 200,000 rays/s.
    # The physical mounting rotation is already applied above: do not flip FOV.
    for axis, samples, low, high in [
            ('horizontal', SENSOR_MODEL['horizontal_samples'], -math.pi, math.pi),
            ('vertical', SENSOR_MODEL['vertical_samples'],
             math.radians(SENSOR_MODEL['vertical_min_deg']), math.radians(SENSOR_MODEL['vertical_max_deg']))]:
        section = child(scan, axis)
        for key, value in dict(samples=samples, resolution=1, min_angle=low, max_angle=high).items():
            child(section, key, value)
    ranges = child(lidar, 'range')
    # FAST-LIO receives the raw device stream on hardware, before Nav2's
    # 12 m filtering. Do not silently shorten its simulated scan to that range.
    for key, value in dict(min=0.1, max=raw_range, resolution=0.01).items():
        child(ranges, key, value)
    noise = child(lidar, 'noise')
    child(noise, 'type', 'gaussian')
    child(noise, 'mean', 0.)
    child(noise, 'stddev', SENSOR_MODEL['range_sigma_m'])
    imu = child(link, 'sensor', name='mid360_imu', type='imu')
    child(imu, 'pose', ' '.join(map(str, [*hardware['imu_position_in_base'],
                                        *np.deg2rad(hardware['mount_rpy_deg'])])))
    child(imu, 'always_on', 'true')
    child(imu, 'update_rate', SENSOR_MODEL['imu_rate'])
    child(imu, 'topic', '/simulation/imu')
    settings = child(imu, 'imu')
    # These noise values are explicit simulation assumptions, not G1 calibration.
    for name, sigma in [('angular_velocity', SENSOR_MODEL['gyro_sigma_rps']),
                        ('linear_acceleration', SENSOR_MODEL['accel_sigma_mps2'])]:
        group = child(settings, name)
        for axis in ('x', 'y', 'z'):
            noise = child(child(group, axis), 'noise', type='gaussian')
            child(noise, 'mean', 0.)
            child(noise, 'stddev', sigma)
    velocity = child(model, 'plugin', filename='ignition-gazebo-velocity-control-system',
                     name='gz::sim::systems::VelocityControl')
    child(velocity, 'topic', '/simulation/drive')
    odometry = child(model, 'plugin', filename='ignition-gazebo-odometry-publisher-system',
                     name='gz::sim::systems::OdometryPublisher')
    for key, value in dict(odom_topic='/simulation/odometry', odom_frame='world',
                           robot_base_frame='base_link', dimensions=3, odom_publish_frequency=50).items():
        child(odometry, key, value)

