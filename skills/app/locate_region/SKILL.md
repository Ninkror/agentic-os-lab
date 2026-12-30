---
name: locate_region
description: 定位黄色连通区域并保存任务内参考
---

# locate_region

`await apps.run("locate_region", color="yellow", frame="base", mode="observe", observation=view)`

## 当前观测

目前支持 yellow。可复用单个视点或带 views 的结果，省略 observation 时原位采集。frame 仅指定新采集的坐标系，传入点云沿用原坐标系。base 使用基座高度范围过滤，sensor 的 Z 表示深度。

按点数降序返回 `regions`。最大连通区域为 `target`，位置 position_m 为包围盒中心，bounds_m 是 XYZ 三轴上下界，size_m 是各轴跨度，单位米。未检出时 found=False、target=None，仍可保留 reference。

## 任务内参考

首次带 base_state 的有效区域会保存为静态参考。后续观测不会因目标离开视野而清空参考。`mode="recall"` 仅查询本任务历史，使用 base 且不传 observation。检查 found，source 为 reference。历史数据保留原始采集时刻和位姿，可用于接近规划，实际放置前需要当前观测。
