---
name: robot
description: 机器人感知、坐标变换、机械臂和底盘控制
---

# 机器人接口

使用 `await sdk.robot.<方法>(...)`。参数和字段以能力目录为准。长度用米，时间用秒，底盘角度用弧度，机械臂俯仰用度。车身 +X 向前、+Y 向左、+Z 向上，正 yaw 为逆时针。

## 感知与坐标

| 方法 | 语义 |
| --- | --- |
| get_status() / get_model() | 分别读取后端状态和设备模型。使用模型声明的 base_frame、chassis_frame、joint_ids、gripper_id、workspace_m 和标定 |
| camera_capture() | 采集 RGB，返回 image_path、image_available 和帧信息 |
| camera_capture_point_cloud(frame="sensor") | 采集 XYZRGB。base 使用关节反馈、正解和手眼标定转换到机械臂基座 |
| lidar_scan() | points_m 位于车身帧，ranges_m 相对雷达原点。无效束为 None，不能推断为空闲 |
| frame_transform_points(points_m, source_frame, target_frame) | 使用 TF 转换 1–256 个三维点，返回 points_m |
| frame_project_xy(points_m, source_frame, target_frame) | 使用平面映射或 TF，返回 points_xy_m，不推断目标帧高度 |

保留 frame_id、采集时间和参考位姿。移动后先变换历史坐标，需要当前环境信息时重新采集。文件路径只标识采集产物，分析由有相应能力的 App 完成。

## 关节、夹爪与机械臂

| 方法 | 语义 |
| --- | --- |
| joint_get_state() | physical_pulses 使用字符串键，整数 ID 用 str 转换 |
| joint_set_pulses(pulses, duration_s=None, expected_pulses=None) | 绝对整数脉冲，可附起始反馈 |
| joint_offset_pulse(joint_id, delta_pulse, duration_s=None) | 单个整数 ID，非零整数增量 |
| gripper_get_state() / gripper_set_opening(opening, duration_s=None, expected_pulses=None) | 归一化开口，0 闭合，1 全开 |
| arm_get_pose() / arm_forward_kinematics(pulses) | 分别用当前反馈或完整机械臂脉冲求位姿，正解不含夹爪 |
| arm_inverse_kinematics(position_m, pitch_deg) | 基座帧位置和单个或一组俯仰角，仅求解和正解校验 |
| arm_move_to(position_m, pitch_deg, duration_s=None) | 基座帧绝对目标，保持夹爪 |
| arm_move_by(dx_m=0, dy_m=0, dz_m=0, duration_s=None, frame="base") | 基座帧相对平移，保持腕关节和夹爪 |

省略 duration_s 时按关节行程分配时间。逆解可达不保证轨迹无碰撞。开合反馈无法验证夹持。恢复历史姿态使用事先记录的脉冲，保持夹持时排除 gripper_id。

## 底盘

| 方法 | 语义 |
| --- | --- |
| base_get_state(odometry=None) | 返回 position_m、yaw_rad、速度和反馈帧，支持 fused 或 lidar |
| base_drive(duration_s, vx_m_s=0, vy_m_s=0, wz_rad_s=0) | 速度与时长，可同时平移旋转，到时发零速度 |
| base_move_by(dx_m=0, dy_m=0, max_speed_m_s=None, tolerance_m=None, timeout_s=None, odometry=None, reference=None) | 车身 XY 相对平移，闭环保持起始航向，不避障 |
| base_rotate_by(angle_rad, max_angular_speed_rad_s=None, tolerance_rad=None, timeout_s=None, odometry=None) | 相对旋转，可累计多圈，不避障 |
| base_stop() | 取消本 Kernel 的活跃底盘操作并发送零速度 |
| base_move_simulated(distance_m) | 仅模拟后端 |

平移和旋转默认采用配置的里程计，内置 fused 为融合积分，lidar 为激光，字符串 "none" 表示按时间开环，arrival_checked=False、target_reached=None。反馈中断不会自动降级开环。

## 导航与候选停车位

`base_navigate_by(dx_m=0, dy_m=0, yaw_rad=0, timeout_s=120, mode="execute", goal_candidates=None)`

位移和最终航向相对调用开始时的车身。将同一里程计帧内的目标位置减去当前位置，再按当前航向逆旋转得到相对位移。朝向某点时用 atan2 求方位再减当前航向。

- 单目标使用 dx_m、dy_m、yaw_rad。多目标完整传入 goal_candidates，每项含以上三字段，最多一项 preferred=True。保留共享 keepout 避让圆与用于预检前方空间的 approach_m。
- plan 仅预检，读取 navigation_status、selected_index 和 checked_candidates。索引 0 有效，未选中时为空。候选在同一参考位姿下有效。
- execute 使用机器导航服务。公转驱动行驶时朝向终点，到达后调整最终航向。当前候选受阻时可重选，selected_index 为最终候选的原始下标。二维激光仅覆盖扫描平面，服务缺失时不能自行改为直行。
