# N-01 导航避障工程开发分支

`dev/n01-current` 的当前稳定基线为 **v4.6.34**。
本分支用于日常实车功能迭代、问题修复与集成验证，稳定后合并至 `main`。

## 核心模块

| 模块 | 功能 |
| --- | --- |
| `apps/n01_slam_gui` | 前后端分离的 Web 控制台，支持建图、定位、导航与路线管理 |
| `src/n01_fast_lio_loc` | 自研 FAST-LIO2 C++ 重定位与体素匹配 |
| `src/scan_planner` | 原生 SCAN 全局规划、4WS 局部绕障与 C++ 闭环控制 |
| `src/n01_live_navigation` 与 `scripts/` | 定位桥接、地面标定与栅格导出工具 |

## 常用开发与验证命令

在仓库根目录执行以下命令。

| 用途 | 命令 |
| --- | --- |
| 启动 Web 控制台 | `bash scripts/n01 gui` |
| 构建并部署规划栈 | `bash scripts/n01 deploy` |
| 运行 Python 测试 | `python3 -m pytest -q tests/ apps/n01_slam_gui/tests/` |
| 运行规划器 C++ 测试 | `ctest --test-dir build/scan_planner --output-on-failure` |

## 分支协作与约束

- 日常工程改动提交到 `dev/n01-current`，稳定并通过验收后合入 `main`。

- 科研实验统一在 `research` 分支进行。

- 运行日志、Bag 和 PCD 存放在 `~/lyy/n01_runtime/`，不入库。

- 详细文档见[项目文档索引](docs/README.md)。
