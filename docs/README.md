# N-01 导航项目文档索引

> 更新：2026-12-08。`docs/` 根目录保留当前日常开发、实车运行、调参和验收所需的核心文档、集成测试引用的参考文档与当前交付复盘。历史架构草稿、重复总览和早期复盘统一归档至 `docs/archive/`。

---

## 一、核心常驻文档（`docs/` 根目录）

### 1. 快速上手与实车运行
| 文档 | 用途 |
| --- | --- |
| [PROJECT_INTRODUCTION.md](PROJECT_INTRODUCTION.md) | 项目定位、系统分层与整体介绍 |
| [DEVELOPMENT_GUIDE.md](DEVELOPMENT_GUIDE.md) | 开发环境、编译命令、代码规范与测试入口 |
| [operations.md](operations.md) | 实车启动流程、操作边界与日常运维手册 |
| [KNOWN_ISSUES.md](KNOWN_ISSUES.md) | 当前已知问题与注意事项清单 |

### 2. 参数、底盘模型与防漏改手册（改代码/调参必看）
| 文档 | 用途 |
| --- | --- |
| [parameter_coupling_map.md](parameter_coupling_map.md) | **参数与硬编码耦合关系图（SSOT 防漏改手册 + 30 秒冒烟命令）** |
| [parameter_provenance.md](parameter_provenance.md) | 参数来源与修改纪律 |
| [coordinates_and_chassis.md](coordinates_and_chassis.md) | 坐标系语义、地面平面与四轮转向（4WS）底盘模型 |
| [unified_z_filter.md](unified_z_filter.md) | 统一 Z 轴高度过滤带规则 |

### 3. 验收与测试引用文档
| 文档 | 用途 |
| --- | --- |
| [acceptance_checklist_customer.md](acceptance_checklist_customer.md) | 按甲方需求规格书 V1.1 整理的验收清单 |
| [navigation.md](navigation.md) | 导航算法与位姿连续性参考（被 `test_fast_lio2_integration_contract.py` 引用） |
| [validation.md](validation.md) | 阶段性验证结果与契约记录（被 `test_four_stage_delivery.py` 引用） |
| [甲方需求完成清单与仿真交付报告](acceptance_delivery_20261207/甲方需求完成清单与仿真交付报告.md) | 甲方需求逐项核对、仿真验收证据和现场待确认项 |
| [工程复盘](LESSONS_LEARNED_20261207.md) | Stage 1–3、SLAM 升级与高帧率 3D 验收的工程经验 |

---

## 二、历史归档文档（`docs/archive/`）

以下文档均为 2026-11 迭代过程中的大架构修订稿、重复总览或单项问题复盘，保留备查但不作为当前最新实现依据：

- **历史架构与总览**：[architecture.md](archive/architecture.md)、[current_scheme_summary.md](archive/current_scheme_summary.md)、[system_overview.md](archive/system_overview.md)、[current_constraints.md](archive/current_constraints.md)
- **历史交接与交付范围**：[AI_HANDOFF_INDEX.md](archive/AI_HANDOFF_INDEX.md)、[HANDOFF_WEB_AI_FIX.md](archive/HANDOFF_WEB_AI_FIX.md)、[acceptance_scope.md](archive/acceptance_scope.md)
- **历史阶段复盘与单项报告**：[planning_scheme_gaps.md](archive/planning_scheme_gaps.md)、[slam_runtime_alignment.md](archive/slam_runtime_alignment.md)、[slam_mapping_issue_report.md](archive/slam_mapping_issue_report.md)、[pcd_ego_cleanup.md](archive/pcd_ego_cleanup.md)
