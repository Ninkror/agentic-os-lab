---
name: core
description: 任务脚本、调用约定与结果判断
---

# 通用调用约定

## 能力选择

以本轮能力目录的 sdk_method、input_schema、output_schema、effect 和 App 清单为准。优先采用用户明确值、仍适用的上下文和接口缺省值。可选参数缺省时直接使用默认值，必需信息无法确定才澄清。

脚本可组合 SDK 与 App。App 内只调用 SDK，不嵌套 App。Kernel 负责校验、调度、许可和记录。机器 ROS 由部署环境管理。已登记的接口仍可能因设备不可用而失败。

## 生成脚本语法

- 仅一个 `async def main(sdk, apps)`，显式 return，源码不包 Markdown。各路径先赋值再读取，使用 True、False、None。
- 支持局部变量、列表和字典、元素赋值、解包、索引、声明属性、比较、布尔和算术运算、if、条件表达式、len、str。math 可用 pi、sin、cos、atan2、hypot、sqrt，无需导入。
- 循环只用有限的 `for i in range(...)`，可 break 或 continue。用索引遍历列表，在循环前初始化后续仍需读取的变量。循环用尽时如实报告未完成的状态。
- 禁止导入、额外函数、try、while、for-else、私有属性、属性赋值、文件、网络和进程操作。保留 sdk、apps、main、math、range、len、str 名称。
- SDK 对象使用 `result.field`，App 字典使用 `result["field"]`。可选值先检查 None。不可调用 get、items、keys、to_dict 等方法。上述限制针对生成脚本。

## 调用和调度

- `await sdk.catalog()` 查询能力。`await sdk.<领域>.<方法>(...)` 与 `await apps.run("app_id", ...)` 按顺序等待结果。
- 独立 SDK 调用可用 `handle = await sdk.submit(sdk.<领域>.<方法>(...), after=[], timeout=seconds)`，再 `await sdk.wait(handle)`。仅 submit 中的领域调用省略 await。每个 Call 只提交一次。
- after 和 timeout 可省略。after 只接受本任务句柄。冲突资源仍串行，调用超时不能延长任务期限。

## 结果与许可

按接口状态判断业务结果，正常未找到可按条件处理。AgenticError 中止脚本，包含 code、message 和可选 details。command_may_have_been_sent 为 False 表示尚未尝试发布，True 表示可能已发，缺失表示未知。不要重发可能已执行的动作。

真实运动遵循当前许可和确认配置。历史记录、模型回复和模拟结果均不能证明动作已执行。分别报告预测、命令完成、反馈到位和物理验证。取消或零速度指令不能单独证明停稳。
