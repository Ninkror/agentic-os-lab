---
name: look_around
description: 规划和采集相机视点，支持逐视点结束
---

# look_around

`await apps.run("look_around", ...)` 负责调整视角、采集和恢复。识别与停止条件由调用方决定。

## 视点参数

| 参数 | 取值与缺省行为 |
| --- | --- |
| turning | 默认 arm 由机械臂分配水平视角。base 使用底盘，combined 分配给两者 |
| angles_deg | 非空角度列表，含 0 时先居中。arm 默认居中及两侧，其余模式默认 0、90、180、270 |
| ranges | 默认按 near、middle、far 依次调整俯仰。可传单档或非空列表，current 保持当前姿态作为基准 |
| point_cloud | 默认 True。需要三维定位时保留点云 |
| restore | 默认 True。正常结束时恢复计划开始时的机械臂姿态和已调整的底盘航向，保持夹爪 |

角度相对计划的相机载体基准，以度表示，正向依设备映射和 ROS +Z 约定。各档代表俯仰预设，覆盖范围取决于相机。先调整机械臂再转底盘，同一方位拍完所选俯仰再换方向。正前方工作区可用 `turning="arm", angles_deg=[0], ranges=["near","middle"]`。

## mode 与返回值

- `inspect` 原位采集一次。默认 `execute` 完成全部视点后才返回。
- `plan` 仅读状态并生成计划。后续调用用 `plan_id=scan["id"]`，`status` 查询进度。
- 条件采集用有限循环，每次检查 `scan["has_more_views"]` 后调用 `step`。将 `last_view` 复用于所有尚缺且兼容的分析，保留已取得的结果。传整个计划会重新分析累计的 `views`。
- 目标已满足或视点用尽时调用 `finish`，跳过剩余采集并按 restore 执行恢复。故障或取消不自动恢复。

`remaining_views` 不含恢复步骤，`next_step` 是整数索引。单次观测含 image、可选 cloud、arm_pose、base_state 和时间。移动后保留全部参考信息以便换算坐标。
