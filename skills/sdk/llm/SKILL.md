---
name: llm
description: 文本模型调用
---

# 文本推理

`await sdk.llm.chat(messages, timeout=None)`

- messages 为 1–64 项列表，每项仅含 role 和字符串 content。role 可为 system、user、assistant。
- timeout 以秒计，省略时沿用模型配置。未配置、网络失败或超时按接口报错。
- 返回 content、model、usage、finish_reason。服务可能省略用量和结束原因。

仅传递任务所需文本。接口不会自动读取文件、图像或会话。将回复当作文本处理，不能直接执行或当作硬件反馈。
