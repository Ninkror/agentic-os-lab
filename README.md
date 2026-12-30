# 基于 Agentic OS 的具身智能课程实验

用自然语言给移动机械臂下达任务，观察它如何把相机采集、三维定位、底盘移动和机械臂控制组合起来。两组实验的任务相同，**抓起红色木块放到黄色区域**。改变路径上的障碍物，比较两次实验的接近路线和停车位置。

## 实验演示

### 实验一 · 无障碍搬运

在平整地面放置红色木块和黄色标记，保持两段路径畅通。观察小车在哪里停下、如何复核木块的位置，以及松爪后木块是否落在黄色区域内。

<!-- VIDEO_01_NO_OBSTACLE -->
> 🎬 视频预留位 ①　抓起红色木块放到黄色区域（无障碍物）

### 实验二 · 绕障搬运

在小车与木块之间放置能被激光雷达扫描到的障碍物，并留出绕行空间。观察小车如何绕行、调整停车位置，再完成抓取和放置。

<!-- VIDEO_02_WITH_OBSTACLE -->
> 🎬 视频预留位 ②　抓起红色木块放到黄色区域（有障碍物）

## 软硬件要求

| 项目 | 课程实验环境 |
| --- | --- |
| 机器人 | ROSOrin Pro，Jetson Orin NX、麦克纳姆轮底盘、机械臂和夹爪 |
| 传感器 | RGB-D 相机提供图像和彩色点云。绕障实验使用二维激光雷达 |
| 实验材料 | 红色木块、黄色标记和可选的障碍物 |
| 软件 | Ubuntu、ROS 2 Humble、Python 3.10+、venv 和 pip。安装脚本联网获取 Node.js 及客户端依赖 |
| 自然语言规划 | 兼容 Chat Completions 的模型服务，地址、模型名和密钥由使用者配置 |

仓库包含 Agentic OS 内核、客户端、SDK、ROS 适配器和课程 App。实机的相机、关节反馈、运动学、底盘、里程计等 ROS 服务由机器人系统独立安装和启动。绕障实验还需要激光扫描和 `orbit_navigation` 接口及服务。

## 内置 Skill 和 App

[Skill](skills/) 提供接口说明和调用规则。5 个 SDK Skill 分别介绍任务脚本（`core`）、机器人控制（`robot`）、主机信息与等待（`system`）、文本推理（`llm`）和显式记忆（`memory`）。另有 6 个 App Skill，与下表一一对应。

| App | 功能 | Skill |
| --- | --- | --- |
| [default_pose](apps/default_pose/) | 设置机械臂和夹爪的设备默认姿态 | [使用说明](skills/app/default_pose/SKILL.md) |
| [look_around](apps/look_around/) | 切换视角并采集图像和点云，支持提前结束 | [使用说明](skills/app/look_around/SKILL.md) |
| [locate_block](apps/locate_block/) | 定位彩色方块，返回候选位置和尺寸 | [使用说明](skills/app/locate_block/SKILL.md) |
| [locate_region](apps/locate_region/) | 定位黄色连通区域，返回中心和边界 | [使用说明](skills/app/locate_region/SKILL.md) |
| [pick_block](apps/pick_block/) | 根据定位结果规划接近位置、微调底盘并抓取 | [使用说明](skills/app/pick_block/SKILL.md) |
| [place_block](apps/place_block/) | 在区域内选择可达落点，放下后收回机械臂 | [使用说明](skills/app/place_block/SKILL.md) |

外层任务脚本可以将同一视点交给两个定位 App，找齐所需目标后结束观察。移动后再用当前视野复核。底盘绕障由 `sdk.robot.base_navigate_by` 请求机器上的导航服务完成，抓放时的短距离微调使用直连底盘接口。

## 快速开始

在源码目录运行，安装目标须位于源码目录之外且为空。初次安装默认使用模拟后端。

```bash
python3 deploy/install.py --root "$HOME/agentic_os"
"$HOME/agentic_os/bin/agentic" kernel start
"$HOME/agentic_os/bin/agentic" status
"$HOME/agentic_os/bin/agentic" kernel stop
```

在安装目录的 `config/agentic.toml` 中填写 `[llm]` 下的 `base_url` 和 `model`。密钥通过环境变量 `AGENTIC_LLM_API_KEY` 或安装目录的 `config/secrets.env` 提供。配置完成后，可先只生成脚本，不执行动作。

```bash
"$HOME/agentic_os/bin/agentic" plan "抓起红色木块放到黄色区域"
```

[课程实机配置](config/agentic.example.toml) 保留了实验车的手眼标定、坐标变换和控制参数。**该示例已允许实机动作并关闭逐次确认。** 切换到 ROS 前请核对本机的话题、服务、标定和运动许可。

## 本地测试

Python 模拟测试无需连接机器人或模型。单独开发客户端时需要 Node.js 22.19+ 和 npm。

```bash
python3 -m pip install -e .
python3 -m unittest discover -s tests
cd client
npm ci --ignore-scripts
npm test
```
