#!/usr/bin/env python3
"""根据硬件参数和上游模板生成导航配置，不启动 ROS 节点或连接 G1。"""
from g1_nav.paths import ROOT, VENDOR_ROS
import argparse
import json
import math
from pathlib import Path

import yaml
from g1_nav.configuration.common import config_digest, validate_config, saved_map_resolution, planning_footprint



def write_yaml(path, data):
    """以原有键顺序写入 YAML，便于人工检查生成结果。"""
    path.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True))


def generate(root, nav_template, source_root=None):
    """生成 Livox、FAST-LIO、RTAB-Map 建图、GICP 定位和 Nav2 配置。"""
    # 统一转为绝对路径，避免脚本从不同工作目录启动时写错位置。
    root = root.expanduser().resolve()
    config_dir = root / 'config'
    generated_dir = config_dir / 'generated'
    generated_dir.mkdir(parents=True, exist_ok=True)
    hardware = yaml.safe_load((config_dir / 'hardware.yaml').read_text())
    validate_config(hardware)
    body_footprint = hardware.get('body_footprint', hardware['footprint'])
    map_resolution = saved_map_resolution(root, hardware)

    # 每张地图使用独立目录，建图数据库和二维地图不会互相覆盖。
    maps = root / 'maps' / hardware['map_name']
    maps.mkdir(parents=True, exist_ok=True)
    source = (source_root or VENDOR_ROS).expanduser().resolve()

    # 在 FAST-LIO 官方 MID-360 模板上覆盖本项目需要调整的参数。
    fastlio = yaml.safe_load((source / 'FAST_LIO_ROS2' / 'config' / 'mid360.yaml').read_text())
    p = fastlio['/**']['ros__parameters']
    p.update(filter_size_surf=0.15, filter_size_map=0.20, runtime_pos_log_enable=False)
    p['preprocess']['blind'] = hardware['scan_min_range']
    # Livox CustomMsg 中 MID-360 有 4 条扫描线，点时间偏移的单位为纳秒。
    p['preprocess'].update(lidar_type=1, scan_line=4, timestamp_unit=3)
    # 使用雷达内部点云到 IMU 的固定外参，关闭运行时外参估计。
    p['mapping'].update(extrinsic_est_en=False,
                        extrinsic_T=hardware['lidar_in_imu_translation'],
                        extrinsic_R=hardware['lidar_in_imu_rotation'])
    # 沿用传感器时间戳。只有实测存在固定偏差时才修改此偏移。
    p['common'].update(lid_topic='/livox/lidar', imu_topic='/livox/imu',
                       time_sync_en=False,
                       time_offset_lidar_to_imu=hardware['time_offset_lidar_to_imu'])
    p['publish'].update(scan_publish_en=True, scan_bodyframe_pub_en=True,
                        dense_publish_en=True, map_en=False)
    # 在线导航只消费发布的话题，不额外落盘保存稠密点云。
    p['pcd_save']['pcd_save_en'] = False
    write_yaml(generated_dir / 'fastlio.yaml', fastlio)

    # G1 上的雷达上报为设备类型 35（Mid360s），而不是类型 9（MID360）。
    livox = json.loads((source / 'livox_ros_driver2' / 'config' / 'MID360s_config.json').read_text())
    livox['Mid360s']['host_net_info'][0]['host_ip'] = hardware['host_ip']
    # 项目只连接一台雷达，保留模板中的首个设备配置并替换实际 IP。
    livox['lidar_configs'] = [livox['lidar_configs'][0]]
    livox['lidar_configs'][0]['ip'] = hardware['lidar_ip']
    # 驱动保持原始雷达坐标；内部雷达-IMU 外参交给 FAST-LIO，安装姿态由后续 TF 处理。
    livox['lidar_configs'][0]['extrinsic_parameter'] = dict(roll=0.0, pitch=0.0, yaw=0.0, x=0, y=0, z=0)
    (generated_dir / 'MID360_config.json').write_text(json.dumps(livox, indent=2)+'\n')

    # RTAB-Map 只用于关键帧、ICP 回环和六自由度位姿图优化。
    shared = {
        # 坐标系、订阅源及消息同步策略。
        'use_sim_time': False,
        'frame_id': 'base_link', 'map_frame_id': 'map', 'odom_frame_id': 'odom',
        'subscribe_depth': False, 'subscribe_rgb': False, 'subscribe_rgbd': False,
        'subscribe_stereo': False, 'subscribe_scan': False, 'subscribe_scan_cloud': True,
        'subscribe_odom': True, 'subscribe_odom_info': False,
        'approx_sync': False, 'topic_queue_size': 30, 'sync_queue_size': 30,
        'qos': 1, 'qos_odom': 1, 'qos_scan': 1,
        'publish_tf': True, 'tf_delay': 0.05, 'tf_tolerance': 0.20,
        'database_path': str(maps / 'map.db'), 'latch': True,
        'pub_loc_pose_only_when_localizing': True,
        # 使用点云 ICP 做六自由度配准，并利用 IMU 重力方向约束姿态。
        'Rtabmap/DetectionRate': '1.0', 'Rtabmap/LoopThr': '0.11',
        'Reg/Strategy': '1', 'Reg/Force3DoF': 'false',
        'Optimizer/Slam2D': 'false', 'Mem/UseOdomGravity': 'true',
        'Icp/Strategy': '0', 'Icp/PointToPlane': 'true', 'Icp/VoxelSize': '0.15',
        'Icp/PointToPlaneK': '20', 'Icp/Iterations': '30',
        'Icp/MaxCorrespondenceDistance': '0.50', 'Icp/MaxTranslation': '1.0',
        'Icp/MaxRotation': '0.78', 'Icp/CorrespondenceRatio': '0.20',
        # 开启空间邻近检测，并限制局部图规模和位姿更新间隔。
        'RGBD/ProximityBySpace': 'true', 'RGBD/ProximityMaxGraphDepth': '0',
        'RGBD/ProximityPathMaxNeighbors': '5', 'RGBD/LocalRadius': '5',
        'RGBD/CreateOccupancyGrid': 'true', 'RGBD/LinearUpdate': '0.10',
        'RGBD/AngularUpdate': '0.10', 'Mem/STMSize': '30',
        # 从三维点云生成占据栅格；高度与机器人轮廓来自硬件配置。
        'Grid/Sensor': '0', 'Grid/3D': 'true', 'Grid/CellSize': '0.05',
        'Grid/RangeMax': str(hardware['scan_max_range']),
        'Grid/NormalsSegmentation': 'false',
        'Grid/MaxGroundHeight': str(hardware['static_map'].get('min_height', hardware['obstacle_min_height'])),
        # Retain 20 cm floor-offset allowance + one 5 cm voxel for final local
        # floor classification. The exported/navigation height limit stays unchanged.
        'Grid/MaxObstacleHeight': str(hardware['static_map'].get('max_height', hardware['obstacle_max_height']) + 0.25),
        # Classify height near the robot; accumulated map Z drift is not floor height.
        'Grid/RayTracing': 'true', 'Grid/MapFrameProjection': 'false',
        'Grid/FootprintLength': str(max(x[0] for x in body_footprint)-min(x[0] for x in body_footprint)),
        'Grid/FootprintWidth': str(max(x[1] for x in body_footprint)-min(x[1] for x in body_footprint)),
        'Grid/FootprintHeight': str(hardware['static_map'].get('max_height', hardware['obstacle_max_height'])),
    }
    shared.update({'Mem/IncrementalMemory': 'true', 'Mem/InitWMWithAllNodes': 'false'})
    write_yaml(generated_dir / 'rtabmap_mapping.yaml', {'/**': {'ros__parameters': shared}})

    localizer = dict(hardware['gicp'])
    localizer.update(map_file=str(maps / 'map.pcd'),
                     min_height=hardware['gicp'].get('min_height', hardware['obstacle_min_height']),
                     max_height=hardware['gicp'].get('max_height', hardware['obstacle_max_height']),
                     max_range=hardware['scan_max_range'])
    write_yaml(generated_dir / 'gicp_localization.yaml',
               {'gicp_localizer': {'ros__parameters': localizer}})

    # 从 Nav2 官方模板中只保留本项目实际启动的服务器，减少无效配置。
    nav = yaml.safe_load(nav_template.expanduser().read_text())
    keep = ['bt_navigator', 'controller_server', 'local_costmap', 'global_costmap',
            'planner_server', 'map_server', 'velocity_smoother', 'behavior_server']
    nav = {key: nav[key] for key in keep}

    def use_wall_clock(obj):
        """递归关闭模板中各节点的仿真时钟。"""
        if isinstance(obj, dict):
            for key, value in obj.items():
                if key == 'use_sim_time': obj[key] = False
                else: use_wall_clock(value)
        elif isinstance(obj, list):
            for value in obj: use_wall_clock(value)

    use_wall_clock(nav)

    # 行为树使用本项目裁剪后的 XML，并统一导航坐标系和里程计话题。
    bt = nav['bt_navigator']['ros__parameters']
    navigation = hardware['navigation']
    smac, mppi, rpp = (navigation[name] for name in ('smac_2d', 'mppi', 'rpp'))
    bt.update(global_frame='map', robot_base_frame='base_footprint', odom_topic='/odom',
              # 控制器周期为 100 ms，取消动作不能仅等模板默认的 20 ms。
              default_server_timeout=500,
              default_nav_to_pose_bt_xml=str(config_dir / 'bt' / 'navigate.xml'),
              default_nav_through_poses_bt_xml=str(config_dir / 'bt' / 'navigate_through_poses.xml'))
    bt['plugin_lib_names'] = [
        'nav2_compute_path_to_pose_action_bt_node', 'nav2_compute_path_through_poses_action_bt_node',
        'nav2_remove_passed_goals_action_bt_node',
        'nav2_is_path_valid_condition_bt_node', 'nav2_globally_updated_goal_condition_bt_node',
        'nav2_truncate_path_action_bt_node', 'nav2_truncate_path_local_action_bt_node',
        'nav2_goal_reached_condition_bt_node',
        'nav2_recovery_node_bt_node', 'nav2_clear_costmap_service_bt_node',
        'nav2_follow_path_action_bt_node', 'nav2_rate_controller_bt_node', 'nav2_pipeline_sequence_bt_node',
        'nav2_back_up_action_bt_node', 'g1_navigation_bt']
    padded = planning_footprint(hardware)
    # Nav2's BT helper nodes have their own node names. Wildcard overrides also
    # reach those helpers, rather than silently using empty/default parameters.
    nav['/**'] = {'ros__parameters': {
        'recovery_footprint': json.dumps(padded),
        'escape_body_footprint': json.dumps(hardware['footprint']),
        'recovery_goal_tolerance': navigation.get('xy_goal_tolerance', .1),
        'goal_reached_tol': navigation.get('xy_goal_tolerance', .1),
        'recovery_progress_timeout': float(navigation.get('progress_timeout',6.)),
        'blocked_wait_timeout': float(navigation.get('blocked_wait_timeout', 0.)),
        'enable_backup_recovery': navigation.get('enable_backtrack_recovery', True)}}
    nav['behavior_server']['ros__parameters'] = {
        'use_sim_time': False, 'costmap_topic': 'local_costmap/costmap_raw',
        'footprint_topic': 'local_costmap/published_footprint', 'cycle_frequency': 10.0,
        'behavior_plugins': ['escape'], 'escape': {'plugin': 'g1_navigation/G1Escape'},
        'global_frame': 'odom', 'robot_base_frame': 'base_footprint',
        'transform_tolerance': .20, 'simulate_ahead_time': 2.0}

    # MPPI通过同一个求解器选择vx/vy/wz，批大小兼顾预测效果与CPU开销。
    controller = nav['controller_server']['ros__parameters']
    controller.update(controller_frequency=hardware['navigation']['controller_frequency'],
                      odom_topic='/odom', min_y_velocity_threshold=0.001,
                      failure_tolerance=hardware['navigation']['controller_retry_timeout'])
    navigation = hardware.get('navigation', {})
    # A few centimetres of gait sway or tiny yaw reversals are not progress.
    # Real final alignment still advances the native pose progress checker.
    controller['progress_checker'] = {
        'plugin': 'nav2_controller::PoseProgressChecker',
        'required_movement_radius': 0.05, 'required_movement_angle': 0.15,
        'movement_time_allowance': navigation.get('progress_timeout', 6.0)}
    xy_tolerance = navigation.get('xy_goal_tolerance', 0.10)
    controller['general_goal_checker'].update(
        plugin='g1_navigation::G1PrecisionGoalChecker',
        # Keep the complete arrival contract. The controller aims closer in
        # free space, while a constrained stand may use the requested circle.
        xy_goal_tolerance=xy_tolerance,
        yaw_goal_tolerance=navigation.get('yaw_goal_tolerance', 0.15),
        trans_stopped_velocity=0.02, rot_stopped_velocity=0.03, settle_time=0.8,
        # 转向期间仍复核 XY，避免进入容差圈后漂移出圈却判定成功。
        stateful=False)
    max_x, max_y, max_yaw = (hardware['max_forward_speed'],
                             hardware['max_lateral_speed'], hardware['max_yaw_speed'])
    acc_x, acc_y, acc_yaw = (hardware['linear_acceleration'],
                             hardware['lateral_acceleration'], hardware['angular_acceleration'])
    natural = navigation.get('natural_walking', True)
    goal_heading_distance = navigation.get('goal_heading_distance', 0.80) if natural else 0.5
    controller['FollowPath'] = {
        'plugin': ('g1_navigation::G1HeadingController' if natural
                   else 'nav2_mppi_controller::MPPIController'),
        'time_steps': mppi['time_steps'], 'model_dt': 0.10, 'batch_size': mppi['batch_size'],
        # Retain the measured smoother exploration widths. Upstream's larger
        # defaults increased terminal wandering in the same G1 regression.
        # Its default batch count adds candidate diversity without wider jumps.
        'vx_std': 0.12, 'vy_std': 0.10, 'wz_std': 0.16,
        'vx_max': max_x, 'vx_min': -min(max_x, 0.25),
        'vy_max': max_y, 'wz_max': max_yaw,
        # Humble/Nav2 1.1 的 MPPI 不读取 ax/ay/az 参数；加速度由下游平滑器约束。
        # Retain enough path for the configured prediction horizon at the speed limit.
        'iteration_count': 1, 'prune_distance': max(1.5, max_x*mppi['time_steps']*.10+.25),
        # One additional native soft-reset batch stays inside the same control
        # calculation. It may find a valid corner trajectory without emitting
        # a stop pulse; exhausted searches still fail and stop normally.
        'retry_attempt_limit': 2,
        'transform_tolerance': 0.3, 'temperature': 0.3, 'gamma': 0.015,
        # 候选轨迹显示抽稀，限制RViz接收和渲染开销。
        'motion_model': 'Omni', 'visualize': True,
        'TrajectoryVisualizer': {'trajectory_step': 20, 'time_step': 5},
        'critics': ['ConstraintCritic', 'CostCritic', 'GoalCritic', 'GoalAngleCritic',
                    'PathAlignCritic', 'PathFollowCritic', 'TwirlingCritic', 'G1MotionCritic'],
        'ConstraintCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 4.0},
        # Nav2's upstream replacement for ObstaclesCritic (#4057/#4090):
        # rank clearance by centre cost while collision-checking the rectangle.
        # A footprint edge entering the inscribed band must not flatten all
        # nearby trajectory scores to the same inferred distance.
        'CostCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': float(mppi['obstacle_weight']),
                       'critical_cost': 300.0, 'consider_footprint': True,
                       'collision_cost': 1000000.0, 'near_goal_distance': .5},
        # Default to native goal weights so final-goal attraction does not
        # overwhelm path/clearance scoring before a bench corner. Precision
        # closing and the goal checker own the actual arrival tolerances.
        'GoalCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': float(mppi['goal_weight']),
                       'threshold_to_consider': 1.4},
        'GoalAngleCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': float(mppi['goal_angle_weight']),
                            # Native yaw scoring starts in the last 15 cm.
                            # The wrapper can start checked pose feedback earlier.
                            'threshold_to_consider': 0.15},
        'PathAlignCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': float(mppi['path_align_weight']),
                            'max_path_occupancy_ratio': 0.05,
                            # A slow start or a corner still needs route guidance.
                            # At 5 cm path spacing, 12 points left the first 60 cm
                            # without this cost and let endpoint attraction cut in.
                            'trajectory_point_step': 2, 'threshold_to_consider': 0.5,
                            'offset_from_furthest': 2},
        'PathFollowCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': float(mppi['path_follow_weight']),
                             # Keep following the detour until the precision
                             # region. Euclidean distance <1.4 m does not mean
                             # the remaining route is a clear straight line.
                             'offset_from_furthest': 2, 'threshold_to_consider': 0.5},
        'TwirlingCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 1.0 if natural else 4.0},
        # 保留指令连续性和净空直线巡航；路线与末段位姿交给原生评分。
        'G1MotionCritic': {'enabled': True,
                           'command_change_weight': 0.05,
                           # Bounded preference only in clear, straight transit;
                           # turn/obstacle/final-approach scoring remains primary.
                           'cruise_cost_weight': 0.8,
                           'linear_acceleration': acc_x, 'lateral_acceleration': acc_y,
                           'angular_acceleration': acc_yaw,
                           'near_goal_distance': 0.5,
                           'lateral_cost_weight': 10.0 if natural else 0.0,
                           'lateral_fade_distance': max(0.8, goal_heading_distance)},
    }
    if natural:
        follow = controller['FollowPath']
        follow.update(precision_approach_distance=.60,goal_heading_distance=goal_heading_distance,heading_linear_acceleration=acc_x,
                      heading_lateral_acceleration=acc_y,heading_angular_acceleration=acc_yaw)
        follow['critics'].extend(['PathAngleCritic', 'PreferForwardCritic'])
        follow['PathAngleCritic'] = {
            'enabled': True, 'cost_power': 1, 'cost_weight': 4.0,
            'offset_from_furthest': 4, 'threshold_to_consider': goal_heading_distance,
            'max_angle_to_furthest': 0.10, 'forward_preference': True}
        follow['PreferForwardCritic'] = {
            'enabled': True, 'cost_power': 1, 'cost_weight': 5.0,
            'threshold_to_consider': goal_heading_distance}

    if navigation['local_planner'] == 'rpp':
        # 可选RPP路径跟踪；此控制器不产生横移，也不额外运行一个MPPI。
        controller['FollowPath'] = {
            'plugin': 'g1_navigation::G1HeadingController',
            'primary_controller': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            'desired_linear_vel': max_x, 'lookahead_dist': .6,
            'min_lookahead_dist': float(rpp['min_lookahead_dist']),
            'max_lookahead_dist': float(rpp['max_lookahead_dist']),
            'lookahead_time': float(rpp['lookahead_time']),
            'use_velocity_scaled_lookahead_dist': True, 'transform_tolerance': .3,
            'min_approach_linear_velocity': min(.12, max_x), 'approach_velocity_scaling_dist': .6,
            'use_collision_detection': True, 'max_allowed_time_to_collision_up_to_carrot': 2.0,
            'use_regulated_linear_velocity_scaling': True, 'use_cost_regulated_linear_velocity_scaling': True,
            'cost_scaling_dist': min(.3, hardware['inflation_radius']), 'cost_scaling_gain': 1.0,
            'inflation_cost_scaling_factor': hardware['cost_scaling_factor'],
            'regulated_linear_scaling_min_radius': .9,
            'regulated_linear_scaling_min_speed': min(.12, max_x),
            'use_rotate_to_heading': True, 'allow_reversing': False,
            'max_angular_accel': acc_yaw, 'rotate_to_heading_angular_vel': max_yaw,
            'max_robot_pose_search_dist': 5.0, 'vx_max': max_x}

    if controller['FollowPath']['plugin'] == 'g1_navigation::G1HeadingController':
        controller['FollowPath'].update(
            heading_response_time=float(navigation['approach_response_time']),
            heading_min_translation=float(navigation['minimum_approach_speed']),
            heading_min_lateral_translation=float(navigation['minimum_lateral_approach_speed']))

    # 全局和局部共用去地面后的观测，让全局重规划也能绕过新障碍。
    for name in ['local_costmap', 'global_costmap']:
        cost = nav[name][name]['ros__parameters']
        # Already dilated by the exact guard margin. A second Nav2 padding
        # would enlarge it again and undo the rounded-corner geometry.
        cost.update(robot_base_frame='base_footprint', footprint=json.dumps(padded),
                    footprint_padding=0.0, transform_tolerance=0.30)
        cost['update_frequency'] = 10.0 if name == 'local_costmap' else 3.0
        cost.pop('robot_radius', None)
        cost.pop('voxel_layer', None)
        cost['inflation_layer'].update(inflation_radius=hardware['inflation_radius'],
                                       cost_scaling_factor=hardware.get('cost_scaling_factor', 3.0))
        cost['obstacle_layer'] = {
            'plugin': 'g1_navigation::ConfirmedObstacleLayer', 'enabled': True,
            # Joint/mesh filtering already removes the body. Clearing the
            # padded footprint would also erase a real table edge while turning.
            'footprint_clearing_enabled': False,
            # 取较高代价：实时扫空只移除本层障碍，不覆盖静态墙体。
            'combination_method': 1,
            # 离地高度已在点云阶段筛选；此处接收全部地图坐标Z值。
            'min_obstacle_height': -10.0, 'max_obstacle_height': 10.0,
            # One labelled scan supplies both hits and real free rays. The
            # native marking pass is disabled; the layer reads the obstacle
            # flag before clearing, so topics from different scans cannot mix.
            'use_obstacle_flag': True,
            'clearing_confirmations': hardware['obstacle_clear_confirmations'],
            'clearing_window': hardware['obstacle_clear_window'],
            'memory_time': hardware['obstacle_memory_time'],
            'far_memory_time': 0.8,
            'near_obstacle_hold_distance': 0.9,
            'max_observation_age': hardware['sensor_timeout'],
            'observation_sources': 'navigation_points',
            'navigation_points': {
                'topic': '/livox/obstacle_points', 'data_type': 'PointCloud2',
                'marking': False, 'clearing': True,
                'min_obstacle_height': -10.0, 'max_obstacle_height': 10.0,
                'obstacle_min_range': hardware['collision_guard']['min_range'],
                'obstacle_max_range': min(8.0, hardware['scan_max_range']),
                'raytrace_min_range': 0.0,
                'raytrace_max_range': min(10.0, hardware['scan_max_range']),
                # Buffer at most the existing safety deadline; the layer also
                # checks original stamps and consumes each scan only once.
                'observation_persistence': hardware['sensor_timeout'],
                'expected_update_rate': hardware['sensor_timeout']}}
        if name == 'local_costmap':
            cost.update(global_frame='odom', width=8, height=8, publish_frequency=5.0,
                        plugins=['static_layer', 'obstacle_layer', 'inflation_layer'])
            # Fixed furniture must remain visible while it enters the lidar's
            # close-range/FOV blind area. Ray clearing only changes live obstacles.
            cost['static_layer'] = {
                'plugin':'nav2_costmap_2d::StaticLayer','map_topic':'/map',
                'map_subscribe_transient_local':True,'subscribe_to_updates':True}
        else:
            cost.update(global_frame='map',
                        resolution=map_resolution,
                        plugins=['static_layer', 'obstacle_layer', 'inflation_layer'])

    nav['planner_server']['ros__parameters']['GridBased'] = {
        # Search inside the SAME allowed position tolerance, not an extra
        # half-tolerance that rejects an otherwise valid station near a bench.
        'plugin': 'nav2_smac_planner/SmacPlanner2D', 'tolerance': xy_tolerance,
        'downsample_costmap': False, 'allow_unknown': False,
        'max_iterations': 250000, 'max_on_approach_iterations': 1000,
        'max_planning_time': float(smac['max_planning_time']),
        'cost_travel_multiplier': float(smac['cost_travel_multiplier'])}
    nav['planner_server']['ros__parameters']['expected_planner_frequency'] = 1.0
    if navigation['global_planner'] == 'navfn':
        nav['planner_server']['ros__parameters']['GridBased'] = {
            'plugin': 'nav2_navfn_planner/NavfnPlanner', 'tolerance': xy_tolerance,
            'allow_unknown': False, 'use_astar': navigation['navfn']['use_astar']}

    # 2D搜索只检查内切圆。复核矩形在行进路段能否通过，失败则重新搜索绕路；
    # 搜索用的临时排除格在返回前恢复，不写入静态/实时地图，不修改目标。
    route = nav['planner_server']['ros__parameters']['GridBased']
    route['primary_planner'] = route['plugin']
    route['plugin'] = 'g1_navigation::G1RoutePlanner'
    # Smac's per-search time budget comes from hardware.yaml; the route
    # wrapper retains its own bounded transit audit and detour checks.

    # 速度平滑器位于局部规划之后，按硬件上限约束最终输出速度和加速度。
    nav['velocity_smoother']['ros__parameters'].update(
        max_velocity=[max_x, max_y, max_yaw], min_velocity=[-min(max_x, 0.25), -max_y, -max_yaw],
        max_accel=[acc_x, acc_y, acc_yaw], max_decel=[-acc_x, -acc_y, -acc_yaw],
        smoothing_frequency=20.0,
        feedback='OPEN_LOOP', odom_topic='/odom', velocity_timeout=hardware['command_timeout'])
    nav['map_server']['ros__parameters']['yaml_filename'] = str(maps / 'map.yaml')
    write_yaml(generated_dir / 'nav2.yaml', nav)

    # Include generator/templates and generated files, not just hardware.yaml.
    # A new map may adopt another resolution without changing hardware.yaml.
    inputs = [Path(__file__), Path(__file__).with_name('common.py'), nav_template.expanduser(),
              source / 'FAST_LIO_ROS2/config/mid360.yaml',
              source / 'livox_ros_driver2/config/MID360s_config.json']
    outputs = ['fastlio.yaml', 'MID360_config.json', 'rtabmap_mapping.yaml',
               'gicp_localization.yaml', 'nav2.yaml']
    (generated_dir / 'generated_state.json').write_text(json.dumps({
        'version': 2, 'project_root': str(root),
        'hardware_sha256': config_digest(config_dir / 'hardware.yaml'),
        'map_resolution': map_resolution,
        'inputs_sha256': {str(path.resolve()): config_digest(path) for path in inputs},
        'outputs_sha256': {name: config_digest(generated_dir / name) for name in outputs}}, indent=2)+'\n')
    print(f'配置已生成：{generated_dir}')
    print(f'地图目录：{maps}')
    if not hardware['hardware_verified']:
        print('硬件参数仍待确认：请核实安装方向、高度和机器人轮廓后再启动建图或导航。')


if __name__ == '__main__':
    # source-root 允许在源码工作空间不位于项目默认路径时显式指定模板目录。
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, default=ROOT)
    parser.add_argument('--nav-template', type=Path, default=Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml'))
    parser.add_argument('--source-root', type=Path)
    args = parser.parse_args()
    generate(args.root, args.nav_template, args.source_root)
