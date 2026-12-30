---
name: pick_block
description: 根据方块定位结果规划接近与执行抓取
---

# pick_block

`await apps.run("pick_block", target=block, mode="plan")`

target 接受定位结果或其 target，须含基座帧 frame_id 和 position_m。保留 base_state 供移动后换算。App 不拍照或识别。默认 mode 为 execute。

## 规划结果

- `prepared` 看 next_action。grasp 表示可抓，base_adjustment 表示待微调，即使 reachable=False 也可用相同参数切换到 execute。adjustment_m 和 adjustment_y_m 分别沿车身 X、Y。
- `needs_approach` 表示需要外部移动。默认 navigation=True，将 approach["goal_candidates"] 原样交给 base_navigate_by。禁用时将 approach 中 dx_m、dy_m 一起交给 base_move_by，保持航向。移动后重新定位。

## 执行结果

- 默认搜索粗、细两组俯仰角，pitch_deg 可指定单个角度。省略 lift_m 时按配置抬升并保持夹紧回到搬运姿态。显式指定时只执行所给抬升量，0 表示不抬升。
- 默认 adjust_base=True。抓取不可达或横向偏差超过配置值时可执行一次开环平移微调，不走导航。返回 needs_relocalization 时需提供新定位再调用。禁止底盘微调时传 False。
- `grip_sequence_completed` 表示动作序列已完成，grasp_verified=False 表示未验证物体在爪内。

标定偏移、接近距离和微调幅度由 App 配置管理。横向居中使用观测位置，工具偏移仅用于求解抓取姿态。
