# N-01 机器人导航避障系统

`main` 是 N-01 机器人导航避障系统的主干发布分支，当前稳定版本为 **2.0**，同步自工程基线 **v4.6.34**。
本分支只合入通过实机验证的稳定变更。

## 核心能力

- **双建图定位后端**：兼容甲方 SLAM3D Lite，支持自研 FAST-LIO2 建图与 C++ 重定位。
- **感知与地图融合**：融合实时感知与先验底图，支持自动地面标定和 2D 栅格边界导出。
- **规划与控制**：原生 SCAN 全局规划、四轮转向（4WS）局部绕障与 C++ 50 Hz 闭环控制。
- **Web 控制台**：前后端解耦，支持建图、定位、导航与路线管理。

## 常用入口

| 命令 | 用途 |
| --- | --- |
| `bash scripts/n01 help` | 查看命令帮助 |
| `bash scripts/n01 gui` | 启动 Web 控制台 |
| `bash scripts/n01 deploy` | 部署系统 |
| `bash scripts/n01 navigation start\|status\|stop` | 启动导航、查看状态或停止导航（三选一） |
| `bash scripts/n01 environment-preflight` | 检查运行环境 |

## 分支说明

| 分支 | 用途 |
| --- | --- |
| `main` | 稳定发布基线 |
| `dev/n01-current` | 工程日常开发 |
| `research` | 科研实验 |

## 目录与运行约束

- 运行日志、Bag 和 PCD 文件统一存放在 `~/lyy/n01_runtime/`，不提交到 Git。
- 不修改外部厂商的 SLAM 栈和底盘栈。
- 详细文档见[项目文档索引](docs/README.md)。
