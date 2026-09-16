#!/usr/bin/env python3
"""Generate configuration without starting ROS nodes or communicating with G1."""
import argparse
import copy
import json
from pathlib import Path

import yaml
from common import config_digest, validate_config


def write_yaml(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True))


def generate(root, nav_template, source_root=None):
    root = root.expanduser().resolve()
    config_dir = root / 'config'
    hardware = yaml.safe_load((config_dir / 'hardware.yaml').read_text())
    validate_config(hardware)
    maps = root / 'maps' / hardware['map_name']
    maps.mkdir(parents=True, exist_ok=True)
    source = (source_root or root / 'ros2_ws' / 'src').expanduser().resolve()

    fastlio = yaml.safe_load((source / 'FAST_LIO_ROS2' / 'config' / 'mid360.yaml').read_text())
    p = fastlio['/**']['ros__parameters']
    p.update(filter_size_surf=0.15, filter_size_map=0.20, runtime_pos_log_enable=False)
    p['preprocess']['blind'] = hardware['scan_min_range']
    # Livox driver2 CustomMsg: four MID-360 lines and nanosecond point offsets.
    p['preprocess'].update(lidar_type=1, scan_line=4, timestamp_unit=3)
    p['mapping'].update(extrinsic_est_en=False,
                        extrinsic_T=hardware['lidar_in_imu_translation'],
                        extrinsic_R=hardware['lidar_in_imu_rotation'])
    p['common'].update(lid_topic='/livox/lidar', imu_topic='/livox/imu',
                       time_sync_en=False, time_offset_lidar_to_imu=0.0)
    p['publish'].update(scan_publish_en=True, scan_bodyframe_pub_en=True,
                        dense_publish_en=True, map_en=False)
    # 保留驱动的原始点和逐点时间；安装外参由 odom_adapter 的 TF 处理。
    p['pcd_save']['pcd_save_en'] = False
    write_yaml(config_dir / 'fastlio.yaml', fastlio)

    # This G1 lidar reports Livox device type 35 (Mid360s), not type 9 (MID360).
    livox = json.loads((source / 'livox_ros_driver2' / 'config' / 'MID360s_config.json').read_text())
    livox['Mid360s']['host_net_info'][0]['host_ip'] = hardware['host_ip']
    livox['lidar_configs'] = [livox['lidar_configs'][0]]
    livox['lidar_configs'][0]['ip'] = hardware['lidar_ip']
    livox['lidar_configs'][0]['extrinsic_parameter'] = dict(roll=0.0, pitch=0.0, yaw=0.0, x=0, y=0, z=0)
    (config_dir / 'MID360_config.json').write_text(json.dumps(livox, indent=2)+'\n')

    shared = {
        'use_sim_time': False,
        'frame_id': 'base_link', 'map_frame_id': 'map', 'odom_frame_id': '',
        'subscribe_depth': False, 'subscribe_rgb': False, 'subscribe_rgbd': False,
        'subscribe_stereo': False, 'subscribe_scan': False, 'subscribe_scan_cloud': True,
        'subscribe_odom': True, 'subscribe_odom_info': False,
        'approx_sync': False, 'topic_queue_size': 30, 'sync_queue_size': 30,
        'qos': 1, 'qos_odom': 1, 'qos_scan': 1,
        'publish_tf': True, 'tf_delay': 0.05, 'tf_tolerance': 0.20,
        'database_path': str(maps / 'map.db'), 'latch': True,
        'pub_loc_pose_only_when_localizing': True,
        'Rtabmap/DetectionRate': '1.0', 'Reg/Strategy': '1', 'Reg/Force3DoF': 'false',
        'Optimizer/Slam2D': 'false', 'Mem/UseOdomGravity': 'true',
        'Icp/Strategy': '0', 'Icp/PointToPlane': 'true', 'Icp/VoxelSize': '0.15',
        'Icp/PointToPlaneK': '20', 'Icp/Iterations': '30',
        'Icp/MaxCorrespondenceDistance': '0.50', 'Icp/MaxTranslation': '1.0',
        'Icp/MaxRotation': '0.78', 'Icp/CorrespondenceRatio': '0.20',
        'RGBD/ProximityBySpace': 'true', 'RGBD/ProximityMaxGraphDepth': '0',
        'RGBD/ProximityPathMaxNeighbors': '5', 'RGBD/LocalRadius': '5',
        'RGBD/CreateOccupancyGrid': 'true', 'RGBD/LinearUpdate': '0.10',
        'RGBD/AngularUpdate': '0.10', 'Mem/STMSize': '30',
        'Grid/Sensor': '0', 'Grid/3D': 'true', 'Grid/CellSize': '0.05',
        'Grid/RangeMax': str(hardware['scan_max_range']),
        'Grid/NormalsSegmentation': 'false',
        'Grid/MaxGroundHeight': str(hardware['obstacle_min_height']),
        'Grid/MaxObstacleHeight': str(hardware['obstacle_max_height']),
        'Grid/RayTracing': 'true', 'Grid/MapFrameProjection': 'true',
        'Grid/FootprintLength': str(max(x[0] for x in hardware['footprint'])-min(x[0] for x in hardware['footprint'])),
        'Grid/FootprintWidth': str(max(x[1] for x in hardware['footprint'])-min(x[1] for x in hardware['footprint'])),
        'Grid/FootprintHeight': str(hardware['obstacle_max_height']),
    }
    mapping = copy.deepcopy(shared)
    mapping.update({'Mem/IncrementalMemory': 'true', 'Mem/InitWMWithAllNodes': 'false'})
    localization = copy.deepcopy(shared)
    localization.update({'Mem/IncrementalMemory': 'false', 'Mem/InitWMWithAllNodes': 'true',
                         'RGBD/LinearUpdate': '0', 'RGBD/AngularUpdate': '0'})
    write_yaml(config_dir / 'rtabmap_mapping.yaml', {'/**': {'ros__parameters': mapping}})
    write_yaml(config_dir / 'rtabmap_localization.yaml', {'/**': {'ros__parameters': localization}})

    nav = yaml.safe_load(nav_template.expanduser().read_text())
    keep = ['bt_navigator', 'controller_server', 'local_costmap', 'global_costmap',
            'planner_server', 'map_server', 'velocity_smoother']
    nav = {key: nav[key] for key in keep}
    def use_wall_clock(obj):
        if isinstance(obj, dict):
            for key, value in obj.items():
                if key == 'use_sim_time': obj[key] = False
                else: use_wall_clock(value)
        elif isinstance(obj, list):
            for value in obj: use_wall_clock(value)
    use_wall_clock(nav)
    bt = nav['bt_navigator']['ros__parameters']
    bt.update(global_frame='map', robot_base_frame='base_footprint', odom_topic='/odom',
              default_nav_to_pose_bt_xml=str(config_dir / 'navigate.xml'),
              default_nav_through_poses_bt_xml=str(config_dir / 'navigate_through_poses.xml'))
    bt['plugin_lib_names'] = [
        'nav2_compute_path_to_pose_action_bt_node', 'nav2_compute_path_through_poses_action_bt_node',
        'nav2_follow_path_action_bt_node', 'nav2_rate_controller_bt_node', 'nav2_pipeline_sequence_bt_node']
    controller = nav['controller_server']['ros__parameters']
    controller.update(controller_frequency=10.0, odom_topic='/odom', min_y_velocity_threshold=0.001)
    controller['progress_checker'].update(required_movement_radius=0.10, movement_time_allowance=20.0)
    controller['general_goal_checker'].update(xy_goal_tolerance=0.25, yaw_goal_tolerance=0.30)
    max_x, max_yaw = hardware['max_forward_speed'], hardware['max_yaw_speed']
    acc_x, acc_yaw = hardware['linear_acceleration'], hardware['angular_acceleration']
    follow = controller['FollowPath']
    follow.update(min_vel_x=0.0, max_vel_x=max_x, min_vel_y=0.0, max_vel_y=0.0,
                  max_speed_xy=max_x, max_vel_theta=max_yaw,
                  acc_lim_x=acc_x, acc_lim_y=0.0, acc_lim_theta=acc_yaw,
                  decel_lim_x=-acc_x, decel_lim_y=0.0, decel_lim_theta=-acc_yaw,
                  vy_samples=1, sim_time=2.5, trans_stopped_velocity=0.03,
                  xy_goal_tolerance=0.25, transform_tolerance=0.30, debug_trajectory_details=False)
    follow['critics'] = ['RotateToGoal', 'Oscillation', 'ObstacleFootprint', 'GoalAlign', 'PathAlign', 'PathDist', 'GoalDist']
    follow['ObstacleFootprint.scale'] = 1.0
    follow.pop('BaseObstacle.scale', None)
    for name in ['local_costmap', 'global_costmap']:
        cost = nav[name][name]['ros__parameters']
        cost.update(robot_base_frame='base_footprint', footprint=json.dumps(hardware['footprint']),
                    footprint_padding=0.05, transform_tolerance=0.30)
        cost.pop('robot_radius', None)
        cost.pop('voxel_layer', None)
        cost['plugins'] = (['static_layer'] if name == 'global_costmap' else []) + ['obstacle_layer', 'inflation_layer']
        cost['obstacle_layer'] = {
            'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True, 'observation_sources': 'scan',
            'scan': {'topic': '/scan', 'data_type': 'LaserScan', 'marking': True, 'clearing': True,
                     'inf_is_valid': False, 'obstacle_min_range': hardware['scan_min_range'],
                     'obstacle_max_range': min(8.0, hardware['scan_max_range']),
                     'raytrace_min_range': hardware['scan_min_range'],
                     'raytrace_max_range': min(10.0, hardware['scan_max_range'])}}
        cost['inflation_layer'].update(inflation_radius=hardware['inflation_radius'], cost_scaling_factor=3.0)
        if name == 'local_costmap': cost.update(global_frame='odom', width=6, height=6)
        else: cost.update(global_frame='map')
    nav['planner_server']['ros__parameters']['GridBased'].update(use_astar=True, allow_unknown=False, tolerance=0.25)
    nav['velocity_smoother']['ros__parameters'].update(
        max_velocity=[max_x, 0.0, max_yaw], min_velocity=[0.0, 0.0, -max_yaw],
        max_accel=[acc_x, 0.0, acc_yaw], max_decel=[-acc_x, 0.0, -acc_yaw],
        feedback='OPEN_LOOP', odom_topic='/odom', velocity_timeout=0.5)
    nav['map_server']['ros__parameters']['yaml_filename'] = str(maps / 'map.yaml')
    write_yaml(config_dir / 'nav2.yaml', nav)
    (config_dir / 'generated_state.json').write_text(json.dumps({
        'project_root': str(root), 'hardware_sha256': config_digest(config_dir / 'hardware.yaml')}, indent=2)+'\n')
    print(f'配置已生成：{config_dir}')
    print(f'地图将保存到：{maps}（实际建图前为空目录）')
    if not hardware['hardware_verified']:
        print('硬件参数仍待确认：请核实安装方向、高度和机器人轮廓后再启动建图或导航。')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--nav-template', type=Path, default=Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml'))
    parser.add_argument('--source-root', type=Path)
    args = parser.parse_args()
    generate(args.root, args.nav_template, args.source_root)
