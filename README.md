# 基于 Agentic OS 的具身智能课程实验

用自然语言给移动机械臂下达任务，观察它如何把相机采集、三维定位、底盘移动和机械臂控制组合起来。

## 实验演示

实验任务为**抓起红色木块放到黄色区域**。

### 无障碍

[![无障碍演示，机器人与红色木块之间的路径畅通](docs/videos/no-obstacle.jpg)](https://raw.githubusercontent.com/Ninkror/agentic-os-lab/main/docs/videos/no-obstacle.mp4)

[▶ 无障碍抓取与放置（01:04）](https://raw.githubusercontent.com/Ninkror/agentic-os-lab/main/docs/videos/no-obstacle.mp4)

### 有障碍

[![有障碍演示，机器人与红色木块之间放有黑色障碍物](docs/videos/with-obstacle.jpg)](https://raw.githubusercontent.com/Ninkror/agentic-os-lab/main/docs/videos/with-obstacle.mp4)

[▶ 绕障抓取与放置（01:01）](https://raw.githubusercontent.com/Ninkror/agentic-os-lab/main/docs/videos/with-obstacle.mp4)

## 软硬件要求

| 项目 | 课程实验环境 |
| --- | --- |
| 机器人 | ROSOrin Pro，Jetson Orin NX、麦克纳姆轮底盘、机械臂和夹爪 |
| 传感器 | RGB-D 相机、二维激光雷达 |
| 软件 | Ubuntu 22.04、ROS 2 Humble、Python 3.10+ |

## 已有 App

| App | 功能 | Skill |
| --- | --- | --- |
| [default_pose](apps/default_pose/) | 设置机械臂和夹爪的设备默认姿态 | [使用说明](skills/app/default_pose/SKILL.md) |
| [look_around](apps/look_around/) | 切换视角并采集图像和点云，支持提前结束 | [使用说明](skills/app/look_around/SKILL.md) |
| [locate_block](apps/locate_block/) | 定位彩色方块，返回候选位置和尺寸 | [使用说明](skills/app/locate_block/SKILL.md) |
| [locate_region](apps/locate_region/) | 定位黄色连通区域，返回中心和边界 | [使用说明](skills/app/locate_region/SKILL.md) |
| [pick_block](apps/pick_block/) | 根据定位结果规划接近位置、微调底盘并抓取 | [使用说明](skills/app/pick_block/SKILL.md) |
| [place_block](apps/place_block/) | 在区域内选择可达落点，放下后收回机械臂 | [使用说明](skills/app/place_block/SKILL.md) |

## 快速部署

在 Ubuntu 上安装依赖并克隆仓库。安装脚本会在仓库内创建 Python 虚拟环境，下载 Node.js 并安装客户端依赖。Python 直接运行 `agentic/` 下的源码，客户端已编译。

```bash
sudo apt install -y git python3-venv curl xz-utils
git clone https://github.com/Ninkror/agentic-os-lab.git
cd agentic-os-lab
bash install.sh
```

在 `config/agentic.toml` 中填写 `[llm]` 下的 `base_url` 和 `model`。密钥填入安装时生成的 `config/secrets.env`，也可以通过环境变量 `AGENTIC_LLM_API_KEY` 提供。

使用 `./bin/agentic chat` 进入对话模式
