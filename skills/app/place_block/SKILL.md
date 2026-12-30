---
name: place_block
description: 在已定位区域内选择落点并放置
---

# place_block

`await apps.run("place_block", region=region, grasp=grasp, mode="plan")`

region 接受基座帧区域定位结果或其 target，保留 position_m、bounds_m、frame_id 和可用的 base_state。可选 grasp 应为已完成的抓取结果，省略时使用配置的方块尺寸。无需指定落点。默认 mode 为 execute。

## 规划结果

- `prepared` 表示区域内有可达的释放姿态。默认搜索俯仰角，pitch_deg 可固定角度。
- `needs_approach` 表示需要外部移动。默认 navigation=True，完整传递 approach["goal_candidates"] 给 base_navigate_by。禁用时将 approach 中 dx_m、dy_m 一起交给 base_move_by。移动后重新定位。
- 历史参考仅用于规划接近。partial_region 表示当前片段不足，放置前需复核。release_height_unreachable 表示释放高度超出工作区，平移底盘无法改变高度。

## 执行结果

使用当前观测。默认 adjust_base=True，逆解失败时可开环前进或后退一次，不走导航。需要固定底盘时传 False。收到 needs_relocalization 后重新定位，再决定是否继续调整。

`place_sequence_completed` 表示已执行到达、松爪、机械臂回默认姿态，夹爪保持释放开度。placement_verified=False 表示未验证最终落点。
