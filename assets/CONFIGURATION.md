# 配置文件说明

本文档说明 `demo-ros2-slam-robot` 仓库内各配置文件的作用、默认值、单位和调整注意事项。默认值以当前仓库文件为准；实车运行时以开发板上的实际配置为准。

> 修改配置前先备份，修改后在待机状态重启对应会话或服务验证。不要用仓库默认值直接覆盖板端已标定的 `motor_hw_config.json`。

## 1. 配置文件总览

| 文件 | 作用 | 加载进程 | 生效方式 |
| --- | --- | --- | --- |
| `config.json` | 底盘尺寸、速度、串口、电机方向、偏航闭环 | 电机桥 | 重启电机桥或操作会话 |
| `imu_config.json` | MPU6050 设备、采样率、零偏和加速度标定 | `rover-imu` | 重启传感器/操作会话 |
| `rf2o_config.json` | RF2O 协方差适配和激光系旋转 | RF2O 适配节点 | 重启传感器/操作会话 |
| `forward_stop_guard.json` | 前方停车守卫、30 秒绕行参数 | 前方守卫节点 | 重启操作会话 |
| `config/rover_slam.yaml` | SLAM Toolbox 建图参数 | `slam_toolbox` | 重启实时建图会话 |
| `config/rover_ekf.yaml` | RF2O + IMU 融合 | `ekf_filter_node` | 重启传感器/操作会话 |
| `config/rover_amcl.yaml` | 存图导航定位 | `amcl` | 重启存图导航会话 |
| `config/rover_nav2.yaml` | 规划、控制、代价地图、行为树、速度平滑 | Nav2 各节点 | 重启导航会话 |
| `config/rover_corridor_costmap.yaml` | 走廊禁行过滤器 | 全局代价地图 | 重启走廊模式会话 |
| `config/usb_cam_node.yaml` | USB 摄像头采集参数 | `usb_cam` | 重启相机/操作会话 |
| `config/rover_usb_camera.yaml` | 相机内参和畸变 | `usb_cam` | 重启相机/操作会话 |
| `config/navigate_*.xml` | 导航行为树 | `bt_navigator` | 重启导航会话 |
| `config/rover_fastdds.xml` | DDS 服务 QoS | Web/服务进程 | 重启容器或服务 |

单位约定：长度 m，速度 m/s，角速度 rad/s，角度除特别说明外为 rad，时间 s，占空比和角度百分比为 %。

## 2. `config.json`：底盘与电机

| 字段 | 默认值 | 说明 |
| --- | --- | --- |
| `wheelbase_x_m` | `0.059` | 底盘中心到前/后轮轴的纵向距离，用于麦轮逆运动学 |
| `wheelbase_y_m` | `0.068` | 底盘中心到左/右轮中心的横向距离 |
| `max_vx_mps` | `0.15` | 最大前进/后退线速度 |
| `max_vy_mps` | `0.10` | 最大横移线速度 |
| `max_wz_radps` | `0.5` | 最大原地旋转角速度 |
| `wheel_speed_at_full_duty_mps` | `0.4` | 100% 占空比对应的名义轮速，仅用于占空比换算，不是编码器实测轮速 |
| `duty_limit_pct` | `35.0` | 电机占空比上限，防止过流和底盘失稳 |
| `deadzone_pct` | `15.0` | 静摩擦死区，输出会映射到死区以上，避免电机不转 |
| `command_timeout_s` | `0.3` | 超过该时间未收到速度指令则归零停车 |
| `telemetry_timeout_s` | `2.0` | 电池电压遥测超过该时间未更新则标记为过期 |
| `serial_device` | `/dev/ttyS1` | 扩展板串口设备 |
| `serial_baudrate` | `1000000` | 串口波特率，需与扩展板一致 |
| `motor_channels` | `[1, 2, 3, 4]` | M1–M4 电机通道顺序 |
| `motor_signs` | `[-1, 1, -1, 1]` | 各轮方向修正系数，实车标定后填写 |
| `hardware_enabled` | `false` | 硬件输出总开关；默认关闭，首次部署不会驱动车轮 |
| `yaw_feedforward` | `0.25` | 偏航角速度前馈系数 |
| `yaw_kp` | `0.1` | 偏航 PI 比例增益 |
| `yaw_ki` | `1.0` | 偏航 PI 积分增益 |
| `yaw_integral_limit` | `0.5` | 偏航积分限幅 |
| `yaw_imu_timeout_s` | `0.2` | 偏航闭环允许的 IMU 数据超时 |
| `yaw_breakaway_mix` | `0.26` | 静止起步脉冲的混合比例，用于克服静摩擦 |
| `yaw_breakaway_time_s` | `0.12` | 起步脉冲持续时间 |
| `yaw_breakaway_rate` | `0.05` | 判定已起转的角速度阈值（rad/s） |
| `yaw_breakaway_hold_s` | `0.5` | 停车后再次允许起步脉冲前的等待时间 |

调整建议：

- 修改速度上限时，同步检查 `config/rover_nav2.yaml` 的 DWB 速度、`velocity_smoother` 和正式 Web 仲裁上限，避免各层不一致。
- `hardware_enabled` 必须由现场确认安全后改为 `true`；修改后重启会话生效。
- `motor_signs`、轮距等底盘参数属于实车标定值，不应仅凭默认值推断。

## 3. `imu_config.json`：MPU6050

| 字段 | 默认值 | 说明 |
| --- | --- | --- |
| `device` | `/dev/i2c-3` | M2 的 I2C 总线设备节点 |
| `address` | `104` | 十进制 104，即 0x68；驱动会读取 WHO_AM_I 校验 |
| `frame_id` | `imu_link` | IMU 坐标系名称 |
| `publish_rate_hz` | `100` | `/imu/data` 发布频率 |
| `gyro_calibration_samples` | `200` | 启动时陀螺零偏采样数 |
| `gyro_variance_rad2_s2` | `0.001` | 陀螺角速度方差 |
| `accel_bias_mps2` | `[0.693, -0.045, -2.2245]` | 加速度零偏，来自六面标定 |
| `accel_scale` | `[0.9895, 0.9935, 1.0132]` | 加速度尺度因子 |
| `accel_variance_mps2_2` | `0.05` | 加速度方差 |

注意：

- 当前 EKF 只融合 Z 轴角速度，`orientation` 和加速度不进入融合。
- 更换 IMU、改变安装方向或排线后，需要重新做零偏和六面标定。
- `address` 只有在 AD0 拉高时才改为 0x69；当前接线为 0x68。

## 4. `rf2o_config.json`：激光里程计适配

| 字段 | 默认值 | 说明 |
| --- | --- | --- |
| `input_topic` | `/odom_rf2o_raw` | RF2O 原始里程计话题 |
| `output_topic` | `/odom_rf2o` | 适配后供 EKF 使用的话题 |
| `pose_variance_m2` | `[0.0004, 0.0004]` | x/y 位姿方差，约等于 0.02 m 标准差 |
| `yaw_variance_rad2` | `0.001218` | 偏航方差，约等于 2° 标准差 |
| `linear_velocity_variance_m2_s2` | `0.0009` | 线速度方差，约等于 0.03 m/s 标准差 |
| `laser_yaw_rad` | `3.141592653589793` | 激光系到车体系的偏航旋转；雷达反向安装时为 π |

该节点把 RF2O 的平面线速度旋转到 `base_link`，并补齐协方差；不改 RF2O 原始源码。协方差是标定结果，除非重新采集验证，否则不要随意调整。

## 5. `forward_stop_guard.json`：前方停车守卫

| 字段 | 默认值 | 说明 |
| --- | --- | --- |
| `scan_topic` | `/scan` | 激光输入 |
| `base_frame` | `base_link` | 车体坐标系 |
| `command_topic` | `/cmd_vel` | 默认输入速度 |
| `safe_command_topic` | `/cmd_vel_safe` | 守卫输出速度 |
| `status_topic` | `/forward_stop_guard/status` | 守卫状态，供页面显示 |
| `odom_topic` | `/odometry/filtered` | 融合里程计 |
| `nav_command_topic` | `/cmd_vel_nav` | Nav2 原始速度，用于判断绕行可行性 |
| `forward_half_angle_deg` | `25.0` | 前向检测半角，总视场约 ±25° |
| `max_distance_m` | `0.6` | 前向检测距离 |
| `min_points` | `3` | 判定障碍所需最少激光点数 |
| `clear_hold_s` | `1.0` | 障碍离开后持续清空多久恢复 |
| `hold_timeout_s` | `30.0` | 持续阻挡多久后尝试绕行 |
| `detour_enabled` | `true` | 是否允许规划绕行 |
| `detour_requires_nav_commands` | `true` | 只有存在 Nav2 速度指令时才考虑绕行 |
| `detour_attempt_s` | `5.0` | 单次绕行尝试时间 |
| `detour_progress_m` | `0.05` | 绕行期间判定“有前进”的最小位移 |
| `command_timeout_s` | `0.5` | 输入速度超时后停车 |

状态流转：

1. 前向区域出现障碍 → `HOLD`，输出零速并显示 30 秒倒计时；
2. 障碍离开并持续清空 `clear_hold_s` → `CLEAR`，恢复原任务；
3. 持续阻挡达到 `hold_timeout_s` 且存在可行路线 → `DETOUR`，允许绕行；
4. 绕行期间没有达到 `detour_progress_m` 的净位移 → 保持停车，等待人工处理。

## 6. SLAM、EKF 和定位

### 6.1 `config/rover_slam.yaml`

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `mode` | `mapping` | 建图模式 |
| `odom_frame` / `map_frame` / `base_frame` | `odom` / `map` / `base_link` | TF 坐标系 |
| `scan_topic` | `/scan` | 激光话题 |
| `map_update_interval` | `1.0` | 地图发布间隔 |
| `min_laser_range` | `0.20` | 近距过滤，抑制车体自身回波 |
| `max_laser_range` | `16.0` | 最大使用距离 |
| `minimum_travel_distance` | `0.02` | 触发地图更新的最小平移 |
| `minimum_travel_heading` | `0.1` | 触发地图更新的最小转角 |

`minimum_travel_distance` 已针对低速小车调小；如果继续增大，短距离移动时地图可能不更新。

### 6.2 `config/rover_ekf.yaml`

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `frequency` | `20.0` | EKF 更新频率 |
| `sensor_timeout` | `0.5` | 传感器超时 |
| `two_d_mode` | `true` | 平面模式 |
| `publish_tf` | `true` | 发布 `odom → base_link` |
| `world_frame` | `odom` | 世界坐标系 |
| `odom0` | `/odom_rf2o` | 激光里程计输入 |
| `imu0` | `/imu/data` | IMU 输入 |
| `odom0_config` | 数组 | 15 位开关，依次为 x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az；当前融合 x、y、yaw、vx |
| `imu0_config` | 数组 | 当前只融合 `vyaw`，即 Z 轴角速度 |
| `*_queue_size` | `10` | 消息队列长度 |
| `imu0_remove_gravitational_acceleration` | `false` | 不融合加速度，不做重力剔除 |

### 6.3 `config/rover_amcl.yaml`

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `robot_model_type` | `nav2_amcl::OmniMotionModel` | 全向底盘运动模型 |
| `set_initial_pose` | `false` | 由页面设置初始位姿，不自动使用默认值 |
| `tf_broadcast` | `true` | 发布 `map → odom` |
| `update_min_d` | `0.05` | 最小平移更新阈值 |
| `update_min_a` | `0.10` | 最小转角更新阈值 |
| `scan_topic` | `/scan` | 激光输入 |

## 7. Nav2

### 7.1 `config/rover_nav2.yaml`

**规划器**

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `GridBased.plugin` | `nav2_navfn_planner/NavfnPlanner` | 全局规划器 |
| `use_astar` | `true` | 使用 A*；关闭时退化为 Dijkstra |
| `allow_unknown` | `false` | 正式配置不允许穿越未知区域；测试档会覆盖为 `true` |
| `tolerance` | `0.0` | 目标点容差，精确落点由控制器处理 |
| `expected_planner_frequency` | `1.0` | 期望规划频率 |

**控制器**

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `controller_frequency` | `10.0` | 控制频率 |
| `odom_topic` | `/odometry/filtered` | 里程计输入 |
| `FollowPath.max_vel_x` | `0.15` | 最大前进/后退速度 |
| `FollowPath.max_vel_y` | `0.10` | 最大横移速度 |
| `FollowPath.max_vel_theta` | `0.5` | 最大角速度 |
| `max_speed_xy` | `0.18` | 平面合速度上限 |
| `acc_lim_x/y` | `0.3` | 线加速度限制 |
| `acc_lim_theta` | `0.5` | 角加速度限制 |
| `vx_samples` / `vy_samples` / `vtheta_samples` | `7` / `9` / `9` | DWB 采样数量 |
| `sim_time` | `1.0` | 轨迹前向仿真时间 |
| `critics` | 见文件 | 包含 RotateToGoal、Oscillation、BaseObstacle、GoalAlign、PathAlign、PathDist、GoalDist |
| `general_goal_checker.xy_goal_tolerance` | `0.1` | 到点位置容差 |
| `general_goal_checker.yaw_goal_tolerance` | `0.2` | 到点航向容差 |
| `progress_checker.required_movement_radius` | `0.05` | 进展检查所需位移 |
| `progress_checker.movement_time_allowance` | `45.0` | 无进展超时 |

**代价地图**

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `global_costmap.resolution` | `0.05` | 全局栅格分辨率 |
| `global_costmap.update_frequency` | `5.0` | 更新频率 |
| `global_costmap.track_unknown_space` | `true` | 保留未知区域 |
| `local_costmap.width/height` | `3` / `3` | 局部 3 m × 3 m 滚动窗口 |
| `local_costmap.track_unknown_space` | `false` | 局部地图不保留未知区域 |
| `obstacle_layer.scan.obstacle_min_range` | `0.20` | 过滤车体自身回波 |
| `obstacle_layer.scan.obstacle_max_range` | `16.0` | 最大障碍距离 |
| `inflation_layer.inflation_radius` | `$(var inflation_radius)` | 由 launch 计算：`max(0.20, robot_radius + 0.04)` |
| `inflation_layer.cost_scaling_factor` | `3.0` | 膨胀代价衰减 |

`robot_radius` 和 `footprint` 由 launch 参数注入，不在该 YAML 中写死。

**速度平滑**

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `smoothing_frequency` | `20.0` | 平滑频率 |
| `feedback` | `OPEN_LOOP` | 开环平滑 |
| `max_velocity` | `[0.15, 0.10, 0.5]` | 与底盘上限一致 |
| `max_accel` / `max_decel` | `0.3` / `-0.3`（角速度 0.5） | 加减速限制 |
| `velocity_timeout` | `0.3` | 速度超时 |

### 7.2 `config/rover_corridor_costmap.yaml`

走廊模式下给全局代价地图挂载 `nav2_costmap_2d::KeepoutFilter`，通过 `/corridor_keepout_info` 和 `/corridor_keepout_mask` 限制可行驶区域，避免规划溢出走廊边界。

### 7.3 行为树文件

| 文件 | 用途 |
| --- | --- |
| `navigate_to_pose.xml` | 常规选点导航：1 Hz 重规划 + FollowPath |
| `navigate_hold_resume.xml` | 遇障停车恢复：最多 31 次、每次间隔 1 s 的重试，约 30 s |
| `navigate_to_frontier.xml` | Frontier 探索目标，使用 `frontier_goal_checker` |
| `navigate_through_poses.xml` | 多点路线，先移除 0.15 m 内已通过的目标 |

## 8. 相机配置

### 8.1 `config/usb_cam_node.yaml`

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `video_device` | `/dev/video0` | 摄像头设备节点 |
| `framerate` | `15.0` | 帧率 |
| `io_method` | `mmap` | 采集方式 |
| `frame_id` | `camera_link` | 相机坐标系 |
| `pixel_format` | `yuyv2rgb` | 输出 RGB，避免压缩流被识别为灰阶 |
| `image_width` / `image_height` | `640` / `480` | 分辨率 |
| `camera_name` | `rover_usb_camera` | 相机名称，用于匹配内参文件 |

### 8.2 `config/rover_usb_camera.yaml`

| 参数 | 值 |
| --- | --- |
| 分辨率 | 640 × 480 |
| 内参 fx / fy | 665.4598 / 668.6833 |
| 主点 cx / cy | 381.8159 / 245.4483 |
| 畸变模型 | `plumb_bob` |
| 畸变系数 | `[-0.24966, -0.16054, 0.00165, 0.00009, 0.39257]` |
| 标定重投影误差 | 约 0.294 px |

内参与 640×480 分辨率绑定。改变分辨率、镜头或安装后需要重新标定，否则会影响图像几何一致性。

## 9. Launch 参数

`launch/rover_navigation.launch.py` 的主要参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `laser_x` / `laser_y` / `laser_z` / `laser_yaw` | 无默认值 | 雷达安装外参，必须显式传入；正式入口使用 `0.027 / 0 / 0.080 / 3.141592653589793` |
| `robot_radius` | 无默认值 | 实测外接圆半径，必须显式传入；正式入口使用 `0.19` |
| `footprint` | `[[0.11, 0.10], [0.11, -0.10], [-0.14, -0.10], [-0.14, 0.10]]` | 矩形足迹，前 0.11、后 −0.14、左右 ±0.10 |
| `start_mapping` | `true` | 是否启动建图栈 |
| `map_yaml` | 空 | 存图导航的地图路径，要求 `start_mapping:=false` |
| `web_mode` | `read_only` | `read_only` / `navigation` / `exploration` / `operator` / `test` |
| `nav2_profile` | `formal` | `formal` 保持 `allow_unknown=false`；`test` 允许未知区域并限速 0.10 m/s |
| `start_motor_bridge` | `false` | 是否启动电机桥 |
| `start_web` | `true` | 是否启动 Web |
| `start_camera` | `true` | 是否启动相机 |
| `stamped_operator_guard` | `false` | 守卫输出是否带时间戳 |
| `start_forward_stop_guard` | `false` | 是否启动前方停车守卫 |
| `motor_config` | `config.json` | 电机配置路径 |
| `offline_corridor` / `corridor_precheck` / `corridor_trial` | 空 | 走廊测试参数，三者互斥，仅测试使用 |

`inflation_radius` 由 launch 自动计算为 `max(0.20, robot_radius + 0.04)`，不在 YAML 中单独配置。

## 10. 环境变量

| 变量 | 默认值 | 说明 |
| --- | --- | --- |
| `ROVER_WEB_HOST` | `127.0.0.1` | Web 监听地址；常驻服务使用 `192.168.4.1` |
| `ROVER_WEB_PORT` | `8766` | Web 端口；正式入口为 `8767` |
| `ROVER_MAP_DIR` | `~/.local/share/rover/maps` | 地图保存目录 |
| `ROVER_OPERATOR_MANUAL_ONLY` | 未设置 | `true` 时只开放手动控制 |
| `ROVER_OPERATOR_NAVIGATION_ONLY` | 未设置 | `true` 时只开放导航 |
| `ROVER_OPERATOR_NAV_HOLD_RESUME` | `false` | 是否使用遇障停车/恢复行为树 |
| `ROVER_STAMPED_OPERATOR_GUARD` | 未设置 | 守卫输出是否带时间戳 |
| `ROVER_BATTERY_MONITOR_CONFIG` | 未设置 | 电池接收模式使用的电机配置路径 |
| `ROS_DOMAIN_ID` | `94`（容器） | ROS 2 域 ID |
| `ROS_LOCALHOST_ONLY` | `1`（容器） | 只在本机通信 |
| `FASTRTPS_DEFAULT_PROFILES_FILE` | `config/rover_fastdds.xml` | DDS QoS 配置 |

`ROVER_CORRIDOR_*`、`ROVER_TEST_RUNS`、`ROVER_WEB_FIELD_TEST`、`ROVER_NAV` 等为内部测试或历史兼容变量，普通部署不要修改。

## 11. 修改建议

1. **速度**：同时检查 `config.json`、`rover_nav2.yaml` 的 DWB 和 `velocity_smoother`，三处上限应一致。
2. **车身尺寸**：修改 launch 的 `footprint` 和 `robot_radius`；膨胀层会按 `max(0.20, robot_radius + 0.04)` 自动变化。
3. **相机**：修改 `usb_cam_node.yaml` 后，如分辨率变化必须重新标定 `rover_usb_camera.yaml`。
4. **守卫**：`clear_hold_s` 应小于 `hold_timeout_s`；绕行阈值 `detour_progress_m` 不要低于定位噪声量级。
5. **电机配置**：板端 `motor_hw_config.json` 是实车标定文件，部署脚本不会覆盖；仓库 `config.json` 只作参考。
6. **安全默认值**：`hardware_enabled` 默认 `false`，首次部署只验证页面和感知链路，确认现场安全后再启用电机。

## 12. 修改后的验证

```bash
# 语法检查
python3 -m compileall -q src

# 板端只读预检（不启停服务）
bash ~/projects/dist/m2-runtime/scripts/preflight.sh

# 只校验发布包，不部署
bash ~/projects/dist/m2-runtime/scripts/deploy.sh --dry-run

# 部署后确认待机、镜像和地图一致性
bash ~/projects/dist/m2-runtime/scripts/verify.sh --wait 30
```

配置相关问题优先查看 `journalctl --user -u rover-operator-base` 和当前操作会话的 `launch.log`，确认参数是否被 launch 覆盖或配置路径是否指向了旧文件。
