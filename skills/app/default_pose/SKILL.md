---
name: default_pose
description: 设置设备默认姿态
---

# default_pose

`await apps.run("default_pose")` 无参数。一次下发设备预设的机械臂关节脉冲和夹爪 500 脉冲。底盘保持不动。

返回关节命令结果，检查 `target_reached` 和 `physical_pulses`。可在 `config/apps/default_pose.toml` 中设置 `duration_s`，0 表示自动。

需要保持夹持时只设置机械臂关节。需要恢复历史姿态时使用之前记录的关节反馈，不能用固定预设替代。
