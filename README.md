# PS02 机械臂运动控制学习项目

本项目用于系统学习七自由度机械臂运动学、动力学、路径规划、轨迹规划及运动控制。统一采用 Franka Panda 七自由度机械臂，仿真环境为 MuJoCo。

当前处于 P0 仿真基础阶段。已有模型加载、关节转动和模型状态读取三个实验。协作前请阅读 [AGENTS.md](AGENTS.md)。

P0 学习记录：[MuJoCo 基础笔记](docs/P0_mujoco_notes.md) · [交互图解 HTML](docs/P0_mujoco_interactive.html)（下载后用浏览器打开，离线可用）。

## 1. 运行环境

本项目使用 Docker 提供统一的 MuJoCo 运行环境，便于在其他电脑上复现。

| 项目 | 版本 / 说明 |
| --- | --- |
| 基础系统 | Ubuntu 22.04 |
| Python | 3.10 |
| MuJoCo | 3.10.0 |
| 推荐镜像名 | `ps02_mujoco:3.10.0` |

当前开发机上如果已经有可用的 `ob_mujoco:3.10.0`，也可以继续直接使用，不必强制重建。其他电脑请按下面步骤从本仓库的 `Dockerfile` 构建镜像。

项目文件默认保存在宿主机。开发时把当前目录挂载到容器 `/workspace`；如果不挂载，也可以直接使用镜像内已复制的项目文件。

## 2. 项目结构

```text
PS02_manipulator_control/
├── Dockerfile                       # 其他电脑构建运行环境
├── requirements.txt                 # Python 依赖
├── AGENTS.md                        # 项目结构、命名与协作规则
├── experiments/
│   └── P0_simulation/
│       ├── 01_load_model.py         # 基础加载与 Viewer
│       ├── 02_rotate_joint1.py      # 位置伺服演示与 joint2 轴观察
│       └── 03_model_data.py         # MjModel / MjData 读取与关节轴验证
├── README.md
└── models/
    ├── SOURCE.txt                   # 模型来源与提交号
    └── franka_emika_panda/          # 官方原始模型，保持不改
        ├── panda.xml
        ├── scene.xml
        ├── LICENSE
        ├── README.md
        └── assets/
```

Panda 模型来自 Google DeepMind 官方 MuJoCo Menagerie 仓库：

- 仓库：https://github.com/google-deepmind/mujoco_menagerie
- 目录：`franka_emika_panda`
- 许可证：Apache-2.0，原文保留在 `models/franka_emika_panda/LICENSE`

## 3. 模型自由度说明

加载 `scene.xml` 后，模型规模为：

- `nq = 9`，`nv = 9`，`nu = 8`
- 机械臂 7 个转动关节：`joint1` ~ `joint7`
- 夹爪 2 个滑动关节：`finger_joint1`、`finger_joint2`
- 机械臂 7 个位置执行器：`actuator1` ~ `actuator7`
- 夹爪 1 个执行器：`actuator8`，通过腱 `split` 同时驱动两个手指

因此，七自由度机械臂本体与夹爪相关自由度是分开的。后续运动学和控制器默认只针对 `joint1` ~ `joint7`。

## 4. 默认状态说明

模型刚加载时，`data.qpos` 和 `data.ctrl` 全为 0。这个默认状态不合理：

- `joint4` 的合法范围是 `[-3.0718, -0.0698]`，默认值 `0` 超出限位
- `actuator4` 的控制范围同样不包含 `0`
- 若直接从该默认状态步进，关节会被限位和重力拉动，启动时出现明显运动

原始 XML 保持不变。`experiments/P0_simulation/01_load_model.py` 会先打印并检查默认状态，再调用模型自带的 `home` 关键帧：

```text
qpos = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853, 0.04, 0.04]
ctrl = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853, 255]
```

该姿态位于关节限位内，夹爪张开，位置执行器目标与当前关节角一致，适合作为本阶段仿真起点。

## 5. 在其他电脑上构建镜像

先安装 Docker。当前用户如果没有 Docker 权限，可执行：

```bash
sudo usermod -aG docker "$USER"
```

随后注销并重新登录，用 `groups` 确认输出中包含 `docker`。

在项目根目录构建镜像。构建时传入当前用户的 UID/GID，挂载目录中新建的文件会归属于当前用户：

```bash
cd PS02_manipulator_control

docker build \
  --build-arg USER_UID="$(id -u)" \
  --build-arg USER_GID="$(id -g)" \
  -t ps02_mujoco:3.10.0 .
```

如果访问 Ubuntu / PyPI 官方源较慢，可改用国内镜像：

```bash
docker build \
  --build-arg USE_CN_MIRROR=1 \
  --build-arg USER_UID="$(id -u)" \
  --build-arg USER_GID="$(id -g)" \
  -t ps02_mujoco:3.10.0 .
```

如果 Docker 守护进程把代理设置成了 `http://127.0.0.1:7890` 这类本机地址，构建容器内无法访问该代理。此时可改用宿主机网络构建：

```bash
docker build --network=host \
  --build-arg USE_CN_MIRROR=1 \
  --build-arg USER_UID="$(id -u)" \
  --build-arg USER_GID="$(id -g)" \
  -t ps02_mujoco:3.10.0 .
```

构建完成后验证 MuJoCo 版本：

```bash
docker run --rm ps02_mujoco:3.10.0 \
  python3 -c "import mujoco; print(mujoco.__version__)"
```

预期输出为 `3.10.0`。

NVIDIA GPU 用户如需在容器内使用显卡渲染，还需要安装宿主机驱动和 NVIDIA Container Toolkit。可用下面的命令检查：

```bash
docker run --rm --gpus all nvidia/cuda:12.6.0-base-ubuntu22.04 nvidia-smi
```

## 6. 启动 Docker

在项目根目录执行。Linux + NVIDIA GPU + X11 窗口显示：

```bash
cd PS02_manipulator_control

xhost +SI:localuser:"$USER"

docker run --rm -it \
  --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e MUJOCO_GL=glfw \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$PWD":/workspace \
  ps02_mujoco:3.10.0
```

当前开发机如果继续使用已有镜像，把最后一行换成 `ob_mujoco:3.10.0` 即可。

如果当前终端没有交互式 TTY，可去掉 `-it`，改为直接在容器中执行 Python 命令。

只做物理仿真、不打开窗口时，可以省略图形相关参数：

```bash
docker run --rm -it \
  -v "$PWD":/workspace \
  ps02_mujoco:3.10.0
```

没有 NVIDIA GPU、但需要打开窗口时，可改用 CPU 软件渲染：

```bash
xhost +SI:localuser:"$USER"

docker run --rm -it \
  -e DISPLAY="$DISPLAY" \
  -e MUJOCO_GL=glfw \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$PWD":/workspace \
  ps02_mujoco:3.10.0
```

这些窗口模式面向 Linux X11。Wayland 桌面通常可通过 XWayland 使用；若无法打开窗口，应先确认 `$DISPLAY` 非空且 `/tmp/.X11-unix` 存在。

## 7. 运行仿真程序

以下入口均从容器内的项目根目录运行。挂载宿主机仓库时可复用原镜像。若使用镜像内置代码，迁移后需要重新构建镜像。

### 7.1 加载模型

进入容器后执行：

```bash
python3 experiments/P0_simulation/01_load_model.py
```

程序会：

1. 加载 `models/franka_emika_panda/scene.xml`
2. 创建 `MjModel` 和 `MjData`
3. 打印 MuJoCo 版本、时间步长、`nq`/`nv`/`nu`、关节、执行器和初始状态
4. 检查默认状态，并应用 `home` 关键帧
5. 打开 MuJoCo Viewer
6. 循环调用 `mj_step()`，同步窗口，并尽量按实际时间运行

关闭可视化窗口后程序结束。若只想运行固定时长，例如 5 秒：

```bash
python3 experiments/P0_simulation/01_load_model.py --duration 5
```

也可以不进入交互式 shell，直接从宿主机启动并运行：

```bash
# 在仓库根目录执行

docker run --rm \
  --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e MUJOCO_GL=glfw \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$PWD":/workspace \
  ps02_mujoco:3.10.0 \
  python3 experiments/P0_simulation/01_load_model.py
```

如果不挂载项目目录，也可以直接运行镜像内已复制的代码：

```bash
docker run --rm \
  --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e MUJOCO_GL=glfw \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  ps02_mujoco:3.10.0 \
  python3 experiments/P0_simulation/01_load_model.py
```

### 7.2 观察 joint1 转动时 joint2 的世界轴

在同一图形环境中执行以下命令。

```bash
python3 experiments/P0_simulation/02_rotate_joint1.py --duration 6
```

脚本以 home 启动，约 1 秒后用 3 秒将 actuator1 的目标从 0° 线性增加到 90°。观察实际关节角与目标的差异。进入 ±0.5° 范围后，程序打印 joint2 的局部轴、世界轴与锚点。世界轴应从约 (0, 1, 0) 转向 (−1, 0, 0)。这里通过 `mj_step` 推进动力学，不能用静态几何计算的精度要求跟踪误差。

### 7.3 读取模型参数并验证关节轴

先做无窗口数值实验：

```bash
python3 experiments/P0_simulation/03_model_data.py
```

程序会依次完成：

1. 打印 `nq`、`nv`、`nu`、`njnt`、`nbody`、`ngeom`、`nsite`、`nsensor`，以及时间步长和频率
2. 打印每个关节、刚体和执行器的基本参数
3. 加载 `home` 关键帧并调用 `mj_forward`，打印 `qpos`、`qvel`、`qacc`、`ctrl`、`qfrc_actuator`
4. 打印全部关节的世界锚点、世界轴，以及 `hand` 的位置、四元数、旋转矩阵和 4×4 齐次变换
5. 保持其他关节为 home，只改 `joint1` 的 `qpos` 为 −90°、−45°、0°、30°、45°、90°
6. 将 `joint2` 世界轴与理论值 `[-sin(theta1), cos(theta1), 0]` 比较，并用 `1e-8` 容差断言

这一步只修改 `qpos` 并调用 `mj_forward`，不调用 `mj_step`，因此 `data.time` 应保持为 0。

若要可视化这六组构型：

```bash
python3 experiments/P0_simulation/03_model_data.py --viewer
```

窗口会默认打开刚体坐标系和关节轴。六组构型依次展示，每组约 2 秒，然后循环。关闭窗口后程序结束。若只想看固定时长，例如 12 秒：

```bash
python3 experiments/P0_simulation/03_model_data.py --viewer --duration 12
```

从宿主机直接运行无窗口实验：

```bash
docker run --rm \
  -v "$PWD":/workspace \
  ps02_mujoco:3.10.0 \
  python3 experiments/P0_simulation/03_model_data.py
```

从宿主机打开 Viewer 时，必须把 `DISPLAY`、X11 套接字和 GPU 渲染参数传进容器。只挂载项目目录并加上 `--viewer` 时，容器内没有 `DISPLAY`，GLFW 会报错，窗口不会出现：

```bash
xhost +SI:localuser:"$USER"

docker run --rm \
  --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e MUJOCO_GL=glfw \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$PWD":/workspace \
  ps02_mujoco:3.10.0 \
  python3 experiments/P0_simulation/03_model_data.py --viewer
```

## 8. 模型加载实验的历史测试结果

下列记录来自目录迁移前的本机测试，复现命令已更新到新路径。

在宿主机项目目录执行：

```bash
docker run --rm \
  --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e MUJOCO_GL=glfw \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$PWD":/workspace \
  ob_mujoco:3.10.0 \
  python3 experiments/P0_simulation/01_load_model.py --duration 6
```

实测结果：

| 检查项 | 结果 |
| --- | --- |
| 模型加载 | 成功加载 `models/franka_emika_panda/scene.xml` |
| MuJoCo 版本 | `3.10.0` |
| 时间步长 | `0.002 s` |
| nq / nv / nu | `9 / 9 / 8` |
| 关节 | `joint1`~`joint7` 为 hinge，`finger_joint1`/`finger_joint2` 为 slide |
| 执行器 | `actuator1`~`actuator7` 为机械臂，`actuator8` 为夹爪 |
| 默认状态 | `qpos` 与 `ctrl` 全 0；`joint4` 和 `actuator4` 超出合法范围 |
| 仿真起点 | 已应用官方 `home` 关键帧，夹爪张开 |
| Viewer | 窗口标题 `MuJoCo : panda scene`，Panda 以 home 姿态显示在地面场景中 |
| 实时性 | 设定 6 s 后，`data.time = 6.000 s`，墙钟约 6.68 s |
| 关闭窗口 | 默认模式下关闭 Viewer 后程序正常结束，`data.time = 19.204 s`，退出码 `0` |
| 退出码 | `0` |
| 原始模型 | 与 Menagerie 官方目录逐文件比对，内容未改动 |

程序打印的关键信息如下：

```text
MuJoCo 版本          : 3.10.0
仿真时间步长         : 0.002000 s
nq（位置自由度）     : 9
nv（速度自由度）     : 9
nu（执行器数量）     : 8
```

### 本机 X11 Viewer 复测（2026-12-29）

在宿主机项目根目录执行以下命令。执行前确认 `DISPLAY` 指向当前 X11 显示，`XAUTHORITY` 指向当前桌面会话的授权文件。**X11 授权文件必须以只读方式挂载**，并通过容器内的 `XAUTHORITY` 指向挂载路径 `/tmp/ps02.Xauthority`。

```bash
docker run --rm --network none \
  --gpus all \
  -e DISPLAY \
  -e XAUTHORITY=/tmp/ps02.Xauthority \
  -e MUJOCO_GL=glfw \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
  --mount "type=bind,source=$XAUTHORITY,target=/tmp/ps02.Xauthority,readonly" \
  --mount type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix,readonly \
  --mount "type=bind,source=$PWD,target=/workspace,readonly" \
  ob_mujoco:3.10.0 \
  python3 -u experiments/P0_simulation/01_load_model.py --duration 6
```

| 检查项 | 本机实测结果 |
| --- | --- |
| Viewer 打开 | `xwininfo` 确认 `MuJoCo : panda scene` 窗口可见（`IsViewable`） |
| Viewer 关闭 | 达到设定时长后窗口自动关闭，进程退出码为 `0` |
| 运行时长 | 最终 `data.time = 6.000 s`，墙钟耗时 `6.46 s` |
| X11 日志 | 提示显示 `:0` 缺少 `NV-GLX` 扩展，本次窗口正常打开和关闭 |

## 9. 模型状态读取实验测试结果

无窗口数值实验：

```bash
docker run --rm \
  -v "$PWD":/workspace \
  ps02_mujoco:3.10.0 \
  python3 experiments/P0_simulation/03_model_data.py
```

可视化实验：

```bash
docker run --rm \
  --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e XAUTHORITY=/tmp/ps02.Xauthority \
  -e MUJOCO_GL=glfw \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
  --mount "type=bind,source=$XAUTHORITY,target=/tmp/ps02.Xauthority,readonly" \
  --mount type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix,readonly \
  -v "$PWD":/workspace \
  ps02_mujoco:3.10.0 \
  python3 -u experiments/P0_simulation/03_model_data.py --viewer --duration 13
```

| 检查项 | 本机实测结果 |
| --- | --- |
| 模型规模 | `nq=9`，`nv=9`，`nu=8`，`njnt=9`，`nbody=12`，`ngeom=82`，`nsite=0`，`nsensor=0` |
| 时间步长 | `0.002 s`，对应 `500 Hz` |
| home 状态 | `qpos` 与 `ctrl` 进入官方 home 关键帧，`data.time = 0` |
| hand 位置 | 约 `[0.554499, 0, 0.624502]` m |
| 关节轴验证 | 六组 `joint1` 角度下，`joint2` 世界轴与 `[-sin(theta1), cos(theta1), 0]` 的最大绝对误差不超过 `3.331e-16` |
| 静态性 | 实验三和可视化过程中 `data.time` 始终为 `0`，未调用 `mj_step` |
| Viewer | 窗口 `MuJoCo : panda scene` 打开，默认显示刚体坐标系和关节轴 |
| 构型切换 | 依次展示 −90°、−45°、0°、30°、45°、90°，随后回到 −90° |
| 退出码 | `0` |

实验三中 `joint1 = 90°` 时的关键输出如下：

```text
joint2 局部旋转轴     : [0. 0. 1.]
joint2 世界旋转轴     : [-1.  0.  0.]
joint2 理论世界轴     : [-1.  0.  0.]
最大绝对误差          : 2.220e-16
当前仿真时间          : 0.000000 s
```


