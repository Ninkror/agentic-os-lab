---
name: locate_block
description: 从彩色点云定位方块
---

# locate_block

`await apps.run("locate_block", color="red", observation=view)` 只做定位。

- color 支持 red（默认）、green、blue、yellow。显式传 None 可同时检测四种颜色。
- observation 可传单个视点或带 views 的观测结果。省略时原位采集。输入需包含有效点云，缺失时报错。
- 多视点先统一参考坐标，再合并相近方块，按到机械臂基座的平面距离从近到远排序。

`found=True` 时 `blocks` 是候选列表，`target` 为最近候选。保留 target 的 position_m、size_m、frame_id 和可用的 base_state。未发现时 found=False、target=None。定位结果没有经过可达性检查。
