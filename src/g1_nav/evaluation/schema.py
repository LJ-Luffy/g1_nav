"""Stable CSV schema, result labels and output defaults."""
from g1_nav.paths import ROOT


OUTPUT = ROOT / 'logs/evaluation'


RESULTS = {4: 'succeeded', 5: 'canceled', 6: 'failed'}


RESULT_NAMES = dict(succeeded='成功', inconsistent_success='成功状态异常（未到达）',
                    canceled='取消', replaced='换目标', failed='失败', interrupted='中断')


MODE_NAMES = dict(hardware='实机导航', dry_run='拟发送速度', simulation='离线模拟', gazebo='Gazebo仿真', mujoco='MuJoCo步态仿真')


TERMINAL_REASONS = dict(
    invalid_goal='目标信息无效', goal_outside_map='目标位于地图外',
    goal_unknown='目标位于未建图区，无法确认通路',
    goal_in_static_obstacle='目标位于静态墙体或障碍物内',
    goal_cannot_fit='目标附近没有容纳机器人轮廓的安全站位',
    goal_pose_unsettled='目标附近持续微调但位姿未改善，无法按要求精度停稳',
    statically_disconnected='静态墙体隔开了当前位置与目标，没有连通路线',
    sdk_error='机器人运动接口报错', blocked_timeout='等待通路超过设置的时限')


GOAL_FIELDS = '''goal_id action mode partial result action_status target_source start_s end_s duration_s sim_duration_s
target_x_m target_y_m target_yaw_rad end_x_m end_y_m end_yaw_rad position_error_m
yaw_error_deg measurement first_motion_s distance_m velocity_distance_m mean_speed_mps
max_speed_mps reverse_m reverse_pct lateral_m lateral_pct turn_time_s pause_count
pause_time_s longest_pause_s pause_reasons planning_attempts replans recoveries
guard_stop_count guard_slow_time_s requested_without_motion_s data_missing_time_s
camera_stall_count camera_max_gap_s camera_mean_receive_fps camera_unknown_time_s
manual_position_error_cm manual_yaw_error_deg manual_collision_count manual_takeover_count
manual_note failure_reason failure_source first_plan last_plan
truth_end_x_m truth_end_y_m truth_end_yaw_rad truth_position_error_m truth_yaw_error_deg
truth_measurement truth_arrival_ok end_localization_error_m target_name target_cycle'''.split()


TRACE_FIELDS = '''t_s sample_gap_s goal_id x_m y_m yaw_rad pose_valid odom_x_m odom_y_m vx_mps vy_mps wz_rps
request_vx_mps request_vy_mps request_wz_rps output_vx_mps output_vy_mps output_wz_rps
output_reason nav2_zero_count fsm_id fsm_age_s fsm_read_code sdk_send_hz sdk_send_count
sdk_call_max_ms sdk_send_max_gap_ms sdk_error_count
sdk_approval_timeout_stops sdk_output_reason gate_compute_ms gate_tick_gap_ms
state blocked recovery_state recovery_reason route_wait_s route_attempts
guard_scale guard_observed_points guard_retained_points guard_nearest_m guard_braking_time_s
guard_nearest_points_xyz guard_blocking_point_xy guard_geometry_frame guard_blocking_stage guard_minimum_gap_m guard_reference_gap_m
cmd_age_s controller_age_s odom_age_s cloud_age_s marking_age_s
localization_age_s cmd_hz controller_hz odom_hz cloud_hz marking_hz localization_hz
cmd_status_age_s camera_state camera_receive_fps camera_display_fps camera_age_s
camera_source_age_s camera_received_frames camera_last_stall_s camera_stall_count
cpu_pct memory_pct recorder_cpu_pct fitness_m2 inlier_ratio
controller_compute_p99_ms controller_compute_max_ms controller_compute_overruns
local_obstacle_layer_peak_ms global_obstacle_layer_peak_ms
local_obstacle_active_cells global_obstacle_active_cells
local_near_retained_cells global_near_retained_cells
local_nearby_evidence global_nearby_evidence
local_ray_cleared_bands global_ray_cleared_bands
local_expired_bands global_expired_bands
speed_mps truth_pose_valid truth_x_m truth_y_m truth_yaw_rad
truth_vx_mps truth_vy_mps truth_wz_rps truth_speed_mps
localization_error_m localization_yaw_error_deg event'''.split()


