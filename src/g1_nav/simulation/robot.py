"""MuJoCo simulated MID-360 sampling and IMU noise parameters."""

# MID-360 nominal geometry/rate, not an optical non-repetitive scan emulator.
# Balance horizontal and vertical sampling: sparse 16-ring scans produced
# nearly collinear five-neighbour floor patches in FAST-LIO. 128x32 retains
# the same 204,800 rays/s while supporting local surface normals.
# 5 simulated lidar packets form one Livox scan; no invented per-point timestamps.
SENSOR_MODEL = dict(horizontal_samples=128, vertical_samples=32, packet_rate=50,
                    packets_per_scan=5, vertical_min_deg=-7., vertical_max_deg=52.,
                    imu_rate=200, range_sigma_m=.01,
                    gyro_sigma_rps=.001, accel_sigma_mps2=.01)
