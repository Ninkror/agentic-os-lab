---
name: system
description: 查询主机信息和等待
---

# 主机与时间

| 调用 | 参数与返回 |
| --- | --- |
| `await sdk.system.info()` | 读取 Kernel 主机的 platform、machine、python |
| `await sdk.system.sleep(seconds)` | 使用单调时钟等待，返回 requested_seconds、elapsed_seconds 和 clock |

seconds 为 0–3600 的有限数值，不接受布尔值。等待可取消，不占设备资源，实际时长包含调度开销。如需显式指定调用期限，使用 sdk.submit 的 timeout。
