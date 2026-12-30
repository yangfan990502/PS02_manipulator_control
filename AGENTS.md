# PS02 协作约定

本文件适用于整个仓库。先阅读 README、当前分支最近提交和本次涉及的脚本。优先遵循用户本轮明确的目标和范围。

## 目录和职责

| 路径 | 用途 |
| --- | --- |
| models/franka_emika_panda/ | Menagerie 原始模型、资源、许可证。保留官方目录名和相对路径，来源记录在 models/SOURCE.txt |
| models/scenes/ | 自定义场景与模型变体，优先引用原模型 |
| experiments/P0_simulation/ | MuJoCo 基础教学实验 |
| experiments/P1_forward_kinematics/ | 后续正运动学验证入口 |
| simulation/mujoco/ | 多个实验共用的模型加载、状态读取与 Viewer 适配 |
| algorithms/ | 按 kinematics、dynamics、path_planning、trajectory_planning、control 划分可复用算法 |
| ros2_ws/src/ | ROS 2 接口、控制器适配与启动配置 |
| tests/ | 可自动复现的数值测试和回归测试 |
| docs/ | 原理推导、设计决策、实验报告 |

目录随首个实际文件创建。仓库根目录保留 README、AGENTS、Dockerfile、依赖与项目配置。算法通过参数和返回值交换数据，避免直接依赖 Viewer 或 ROS 2。先在项目中验证，再按任务提炼到通用 PnC 库。

## 编号与教学

- 阶段目录采用 `P编号_英文主题`，目录内独立实验采用两位顺序号和英文小写下划线名称。课程小节号与脚本编号分开，已有编号保持稳定。
- P0 已有 `01_load_model.py` 和 `02_rotate_joint1.py`。下一项静态验证预留 `03_model_data.py`。新建前先核对仓库，避免覆盖他人的实验。
- 每个实验聚焦一个问题，保留可直接阅读的关键 API 和中文注释。每次只实现约定范围。README 记录运行命令、预期现象及验证状态。
- 当前基准为七轴 Franka Panda 和 MuJoCo 3.10.0。区分 7 个臂关节、2 个手指关节与 8 个执行器。旋转用 rad，平移用 m，时间用 s，显示角度时标明单位。
- 通过名称分别查找关节与执行器。不要把关节 ID 当成 qpos、qvel 或 ctrl 的通用下标。记录历史数组时显式复制，说明坐标系与末端参考点。
- 静态构型验证用 qpos 和 mj_forward，检查仿真时间不变。动态响应用 ctrl 和 mj_step，区分指令、反馈与仿真时间。

## 协作与验证

1. 开工前核对远端分支、工作区和现有改动。方案讨论明确目标、输入输出和验收条件，本地 Codex 负责运行与反馈。保留其他人的未提交工作，遇到同文件冲突先核对。
2. 在宿主机维护源码，优先复用 Docker 环境。模型路径相对脚本或项目根目录解析，不写个人绝对路径。调整入口时一起检查 README、Docker 和测试引用。
3. 对改动执行相关测试。P0 两个窗口脚本可按 README 分别加 `--duration 6` 复测。数值实验给出理论值、误差和容差。明确区分静态检查、无窗口运行与真实 Viewer 测试，未运行项如实注明。
4. 提交按独立任务组织，使用 feat、fix、refactor、docs 或 test 前缀并写清目的。按用户指定的分支与交付方式同步，保留既有提交历史。不要提交本地缓存、日志、授权文件或构建产物。
