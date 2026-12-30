# PS02 · P0 MuJoCo 机械臂仿真基础笔记

> 学习对象：Franka Emika Panda 七轴机械臂  
> 基准环境：Ubuntu 22.04 / Python 3.10 / MuJoCo 3.10.0  
> 代码基准：[f2bc750](https://github.com/yangfan990502/PS02_manipulator_control/commit/f2bc750f25f335c644f464185cda409edbdeb0ea)  
> 整理日期：2026-12-30  
> [配套交互图解（HTML）](P0_mujoco_interactive.html) 下载后使用浏览器打开，离线可用，无需启动 MuJoCo。轴方向和 hand 位置使用当前 Panda 的运动学关系，伺服响应使用简化的教学模型。

## 0. 学习目标与实验进度

P0 的目标是掌握 MuJoCo 作为机器人算法验证平台的基本用法。后续正逆运动学、轨迹规划、动力学控制和强化学习均可复用。

| 实验 | 脚本（experiments/P0_simulation/） | 掌握内容 |
| --- | --- | --- |
| 01 | [01_load_model.py](../experiments/P0_simulation/01_load_model.py) | 加载模型、home 初始化、Viewer、物理步进 |
| 02 | [02_rotate_joint1.py](../experiments/P0_simulation/02_rotate_joint1.py) | 位置伺服驱动、反馈、父关节对下游关节轴的影响 |
| 03 | [03_model_data.py](../experiments/P0_simulation/03_model_data.py) | MjModel/MjData、静态构型、坐标变换、数值断言 |

基础环境、MJCF、Viewer、执行器及六组静态构型验证均已学习或实践。ROS 2 接入、独立运动学求解、力矩控制与视觉抓取场景留给后续阶段。

## P0.1 MuJoCo 的基本组成与运行机制

MuJoCo（Multi-Joint dynamics with Contact）提供多刚体动力学、碰撞接触、约束求解、状态积分及可视化。它可以模拟机器人在控制输入、重力、惯性、摩擦及外力作用下的响应。

~~~mermaid
flowchart TD
    A["规划或控制算法"] -->|"执行器指令 u"| B["MuJoCo 执行器"]
    B -->|"广义驱动力"| C["动力学与约束求解"]
    C --> D["时间积分"]
    D --> E["机器人状态 q、v"]
    E -->|"状态反馈"| A
    E --> F["Viewer 与数据记录"]
~~~

与 PS01 阿克曼控制实验类似，控制器根据状态产生新的控制输入。MuJoCo 负责仿真控制对象的响应，控制算法仍可有自己的模型、求解器和控制周期。

| 对象 | 作用 |
| --- | --- |
| MJCF/XML | 机器人结构、物理参数、执行器与环境描述 |
| MjModel | 编译后的结构、物理参数、索引 |
| MjData | 当前状态、控制输入、派生量及计算缓存 |
| mj_forward | 按当前状态重新计算相关物理量，不推进时间 |
| mj_step | 计算动力学并积分，推进一个物理时间步 |
| Viewer | 可视化、交互与调试 |

### 1. 运行环境

宿主机维护源码，Docker 提供一致的环境。复用已有 `ob_mujoco:3.10.0`，或按仓库 Dockerfile 构建 `ps02_mujoco:3.10.0`。官方模型保存在 `models/franka_emika_panda/`，来源、版本记录在 `models/SOURCE.txt`。原模型及许可证保留。

从容器的 /workspace 项目根目录执行：

~~~bash
# 有图形环境
python3 experiments/P0_simulation/01_load_model.py --duration 6
python3 experiments/P0_simulation/02_rotate_joint1.py --duration 6

# 无窗口数值实验
python3 experiments/P0_simulation/03_model_data.py

# 每组构型显示约 2 秒
python3 experiments/P0_simulation/03_model_data.py --viewer --duration 13
~~~

宿主机直接运行无窗口实验：

~~~bash
docker run --rm --network none \
  -v "$PWD":/workspace \
  ob_mujoco:3.10.0 \
  python3 experiments/P0_simulation/03_model_data.py
~~~

窗口模式还需要 DISPLAY、X11 套接字及图形驱动配置。详见 [README](../README.md) 的本机 X11 复测命令，复用现有正常配置，授权文件只读挂载且不提交到 Git。

### 2. 最小仿真循环

~~~python
import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("models/franka_emika_panda/scene.xml")
data = mujoco.MjData(model)
home_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
mujoco.mj_resetDataKeyframe(model, data, home_id)
mujoco.mj_forward(model, data)

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()
~~~

此示例未限速。项目 01 脚本根据墙钟时间推进物理计算，使仿真尽量接近实际时间。仿真速度受计算能力影响，仿真时间不一定等于墙钟时间。

## P0.2 MJCF 与机械臂运动链

### 1. 模型组织

URDF 与 MJCF 均可表达连杆、关节、质量、惯性和几何。MJCF 还原生描述执行器、接触参数、环境与仿真选项。

| 元素 | 作用 |
| --- | --- |
| compiler / option | 角度单位、资源路径、时间步长、积分器等 |
| default | 公共属性与参数继承 |
| asset | 网格、纹理与材质 |
| worldbody | 世界中的刚体树、物体、灯光、相机 |
| body | 刚体及局部参考坐标系 |
| joint | body 相对父 body 的运动自由度 |
| geom | 渲染、碰撞等几何表示，可用于推断质量惯性 |
| site | 刚体上的空间标记/参考坐标系，无独立质量且不参与碰撞 |
| actuator | 执行器、输入范围与输出限制 |
| sensor | 需要输出的传感器量 |
| tendon / equality | 腱传动与等式约束等 |
| keyframe | 预定义状态，例如 home |

`scene.xml` 使用 `<include file="panda.xml"/>` 引入机械臂，并定义地面和灯光。后续需要工作台、障碍、相机时优先新增场景或模型变体，复用官方原模型。

~~~mermaid
flowchart TD
    A["scene.xml"] --> B["panda.xml"]
    A --> C["地面与照明"]
    B --> D["刚体、关节、执行器"]
    B --> E["assets 网格"]
    D --> F["MjModel"]
    E --> F
    C --> F
~~~

### 2. 刚体及关节关系

- body 的 pos/quat 定义参考坐标系相对父 body 的固定变换，关节运动在此基础上叠加。
- joint 的 axis 定义在所属 body 的局部坐标系中。
- 两个嵌套 body 之间没有 joint，代表固定刚性连接，二者随上游关节一起运动。
- site 可用于定义工具中心点（TCP）、传感器参考点或计算雅可比的位置。当前 Panda 无 site，P0 使用 hand 刚体原点，后续抓取需另行定义 TCP。

~~~mermaid
flowchart TD
    W["world"] -->|固定| B["link0"]
    B -->|joint1| L1["link1"]
    L1 -->|joint2| L2["link2"]
    L2 -->|joint3| L3["link3"]
    L3 -->|joint4| L4["link4"]
    L4 -->|joint5| L5["link5"]
    L5 -->|joint6| L6["link6"]
    L6 -->|joint7| L7["link7"]
    L7 -->|固定| H["hand"]
    H -->|finger_joint1| FL["left_finger"]
    H -->|finger_joint2| FR["right_finger"]
~~~

### 3. 关节类型与模型维数

| 类型 | 含义 | nq 增量 | nv 增量 |
| --- | --- | ---: | ---: |
| hinge | 转动关节 | 1 | 1 |
| slide | 滑动关节 | 1 | 1 |
| ball | 球关节，四元数表达姿态 | 4 | 3 |
| free | 三维自由刚体，位置 + 四元数 | 7 | 6 |

nq 是广义位置数组的长度，nv 是广义速度数组的长度，njnt 是关节数量，nu 是执行器控制输入数。nq 和实际独立物理自由度数并不一定相等，等式约束还可能限制实际运动。

**必须记住的题目**：在 Panda 场景中加入一个带 free joint 的无驱动立方体、原执行器不变：

$$
(n_q,n_v,n_u)=(9+7,9+6,8+0)=(16,15,8)
$$

自由刚体的位姿由 3 个平移量和 4 个四元数分量表示，速度由 3 个线速度和 3 个角速度分量表示。执行器数量由驱动配置决定。[交互图解第 3 节](P0_mujoco_interactive.html#dimensions) 可切换关节类型查看维数变化。

### 4. Panda 真实几何参数

七个臂关节均继承 axis="0 0 1"，即各自局部 Z 轴。pos、quat 定义各参考坐标系的相对关系。

| 刚体 | 相对 pos（m） | 参考 quat（w,x,y,z，原始 XML 值） |
| --- | --- | --- |
| link1 | (0,0,0.333) | (1,0,0,0) |
| link2 | (0,0,0) | (1,-1,0,0) |
| link3 | (0,-0.316,0) | (1,1,0,0) |
| link4 | (0.0825,0,0) | (1,1,0,0) |
| link5 | (-0.0825,0.384,0) | (1,-1,0,0) |
| link6 | (0,0,0) | (1,1,0,0) |
| link7 | (0.088,0,0) | (1,1,0,0) |
| hand | (0,0,0.107) | (0.9238795,0,0,-0.3826834) |

数值来自 panda.xml，补齐省略的默认位置与姿态。MuJoCo 的四元数顺序为 w,x,y,z，编译时会归一化。如 quat="1 -1 0 0" 表示绕 X 轴旋转 −90°。

对当前 Panda 七个关节（关节锚点与 body 原点重合，参考角为零），可写成：

$$
{}^{i-1}T_i(q_i)=
\begin{bmatrix}R_i & p_i\\0 & 1\end{bmatrix}
\begin{bmatrix}R_z(q_i)&0\\0&1\end{bmatrix}
$$

$$
{}^0T_{hand}={}^0T_1{}^1T_2\cdots{}^6T_7{}^7T_{hand}
$$

MJCF 中已经包含建立正运动学需要的几何信息。DH、MDH、URDF 和指数积公式是不同的建模表达方法。DH 参数表不是求解 FK 的必要前提，后续仍要复习它的标准化建模原理。

### 5. 核心实验：局部轴与世界轴

Joint1 和 Joint2 的锚点都在 (0,0,0.333) m，两根旋转轴相互垂直，提供两个独立的旋转自由度。

Joint1 为零时，Joint2 局部 Z 轴经过绕 X 轴 −90° 的固定变换后，在世界中表现为 Y 正方向。Joint1 再绕 Z 轴转动，Joint2 在世界中表达为：

$$
{}^{world}a_2=R_z(q_1)R_x(-\pi/2)
\begin{bmatrix}0\\0\\1\end{bmatrix}
=\begin{bmatrix}-\sin q_1\\\cos q_1\\0\end{bmatrix}
$$

| Joint1（度） | Joint2 局部轴 | Joint2 世界轴 |
| ---: | --- | --- |
| −90 | [0,0,1] | [1,0,0] |
| −45 | [0,0,1] | [0.707107,0.707107,0] |
| 0 | [0,0,1] | [0,1,0] |
| 30 | [0,0,1] | [-0.5,0.866025,0] |
| 45 | [0,0,1] | [-0.707107,0.707107,0] |
| 90 | [0,0,1] | [-1,0,0] |

Joint2 局部轴始终为 Z，世界轴随上游旋转而改变。当前锚点位于 Joint1 旋转轴上，位置保持不变。相当于自动驾驶中安装在 base_link 上的固定激光雷达，在 map 中的朝向会随着车辆运动变化。这个关系还会用于雅可比推导。

[交互图解第 1 节](P0_mujoco_interactive.html#axis) 可以拖动 Joint1 角度，同时查看世界轴、hand 世界位置和固定参考值。

## P0.3 Viewer 界面与调试

### 1. Passive Viewer

本项目调用 launch_passive(model, data)。Python 主程序决定何时更新 ctrl、qpos、调用 mj_step，通过 viewer.sync() 同步状态与交互事件。界面自身不会管理本脚本的物理推进。

### 2. 常用操作

| 操作 | 功能 |
| --- | --- |
| 左键拖动 | 绕观察中心旋转视角 |
| 右键拖动 / Shift+右键拖动 | 垂直平面 / 水平平面内平移视角 |
| 滚轮或中键拖动 | 缩放 |
| 左键双击 | 选中刚体 |
| 右键双击 | 重新设置观察中心 |
| Ctrl+右键双击 | 跟踪选定刚体 |
| Esc | 自由相机 |
| Tab / Shift+Tab | 显示或隐藏左右面板 |
| F1 | 快捷键帮助 |
| Ctrl+拖动选定刚体 | 在运行模式与同步支持下施加外部扰动 |

| 面板 | 重点功能 |
| --- | --- |
| Rendering → Label | 显示 Body、Joint、Site、Actuator 等名称 |
| Rendering → Frame | 显示刚体、参考点、世界坐标系，RGB 对应 XYZ |
| Rendering → Joint | 显示关节及其运动轴 |
| Rendering → Contact Point / Force | 接触点与接触力，后续用于抓取 |
| Group enable | 分组显示视觉与碰撞几何 |
| Physics | 重力、步长、求解器等物理选项 |
| Joint | 实际关节位置，与 qpos 对应 |
| Control | 控制输入，与 ctrl 对应，可拖动目标值 |
| Equality | 等式约束等 |

用户已实际完成核心界面操作。建议复习时开启 Body Frame 与 Joint，拖动 actuator1 观察 Joint2 旋转轴变化。在 Passive Viewer 中 Joint 滑块可能禁用，空格暂停未必能暂停 Python 仿真循环，需要由脚本提供相应逻辑。

## P0.4 MjModel 与 MjData

### 1. 当前模型规模

| 参数 | 实际值 |
| --- | ---: |
| nq / nv | 9 / 9 |
| nu | 8 |
| njnt | 9 |
| nbody（含 world） | 12 |
| ngeom | 82 |
| nsite / nsensor | 0 / 0 |
| 时间步长 | 0.002 s |
| 物理频率 | 500 Hz |

七个转动关节由七个位置伺服驱动。两个滑动手指由执行器 actuator8 通过 split 腱传动及等式约束联动，解释了 9 个关节、8 个执行器。

### 2. MjModel 常用参数

| 参数 | 含义 |
| --- | --- |
| model.nq / nv / nu / njnt | 位置、速度、控制数组长度和关节数 |
| model.opt.timestep | 物理时间步长 |
| model.jnt_type / jnt_axis / jnt_range | 关节类型、局部轴、范围 |
| model.jnt_limited | 是否实际启用限位 |
| model.jnt_qposadr / jnt_dofadr | 关节位置/速度数组起始下标 |
| model.jnt_pos | 关节锚点在所属 body 中的位置 |
| model.body_parentid / body_pos / body_quat | 父刚体 ID 与参考位姿 |
| model.body_mass / body_inertia | 质量、主惯量 |
| model.actuator_ctrlrange | 执行器控制输入范围 |

一个 MjModel 可创建多个独立的 MjData，用于不同初始状态或算法的对比实验。修改共享模型参数时要注意对这些实验的影响。

### 3. MjData 常用参数

| 参数 | 含义 |
| --- | --- |
| data.qpos | 广义位置。Panda 前 7 项 rad，后 2 项 m |
| data.qvel | 广义速度。Panda 前 7 项 rad/s，后 2 项 m/s |
| data.qacc | 广义加速度 |
| data.ctrl | 执行器控制输入，语义取决于执行器类型与传动 |
| data.qfrc_actuator | 执行器产生的广义力/力矩 |
| data.qfrc_applied | 用户施加的广义力/力矩 |
| data.xfrc_applied | 施加在刚体上的笛卡尔外力/外力矩 |
| data.time | 累计仿真时间 |
| data.xpos / xquat / xmat | 刚体世界位置、四元数、旋转矩阵 |
| data.xipos | 质心的世界坐标 |
| data.xaxis / xanchor | 关节的世界运动轴与锚点 |
| data.site_xpos / site_xmat | site 的世界位置和旋转矩阵 |

model.body_pos 是参考相对位置，data.xpos 是当前世界位置。正常运动改变 data，而结构参数通常保持固定。对于 ball/free joint，qvel 不能理解成整个 qpos 向量的逐项导数。

### 4. 正确使用索引与数组

~~~python
joint_id = model.joint("joint1").id
qpos_adr = model.jnt_qposadr[joint_id]
dof_adr = model.jnt_dofadr[joint_id]
q1 = float(data.qpos[qpos_adr])
v1 = float(data.qvel[dof_adr])
data.actuator("actuator1").ctrl[0] = 0.5
~~~

关节 ID、qpos 下标、qvel 下标和执行器 ID 分属不同索引体系。Panda 当前简单顺序恰好使部分下标一致，通用代码应按名称和地址查找。

MuJoCo 的 Python 数组通常直接关联内部内存。记录历史数据时用独立副本：

~~~python
history.append(data.qpos.copy())
~~~

读取 hand 的世界齐次变换：

~~~python
import numpy as np
mujoco.mj_forward(model, data)
hand_id = model.body("hand").id
T = np.eye(4)
T[:3, :3] = data.xmat[hand_id].reshape(3, 3)
T[:3, 3] = data.xpos[hand_id]
~~~

$$
{}^{world}T_{hand}=\begin{bmatrix}R_{hand}&p_{hand}\\0&1\end{bmatrix}
$$

修改 qpos 后调用 mj_forward 重新计算派生量。对比 FK 时要统一基座与末端参考点；基座不在世界原点时应做世界系到基座系变换。必要时，在 mj_step 后重新执行 mj_forward 以使派生量匹配当前构型。

## P0.5 执行器、状态赋值与物理步进

### 1. home 关键帧

默认 qpos、ctrl 为零，但 joint4 的合法范围是 [-3.0718,-0.0698] rad，默认零位超限。项目使用官方 home：

~~~text
qpos = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853, 0.04, 0.04]
ctrl = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853, 255]
~~~

home 的速度初始为零，但加速度仍取决于重力、执行器与约束；目标与当前角度相同不能保证严格受力平衡。

### 2. 为什么给角度机械臂就会运动

Panda 使用 general actuator 配置位置伺服。例如 actuator1：

~~~xml
<general class="panda" name="actuator1" joint="joint1"
         gainprm="4500" biasprm="0 -4500 -450"/>
~~~

在默认直接关节传动下，未饱和输出为：

$$
\tau_1=4500(u-q_1)-450\dot q_1
$$

u 是关节目标角（rad）。实际输出受控制与力范围限制（actuator1 继承的力矩范围约 ±87 N·m），关节本身也有阻尼和附加惯量。其他关节增益及限幅不同。actuator8 控制范围 0～255，0 为闭合目标，255 为完全张开目标。

~~~mermaid
flowchart TD
    A["目标角 data.ctrl"] --> B["位置伺服执行器"]
    B --> C["关节力矩"]
    C --> D["动力学与时间积分"]
    D --> E["实际 q、v"]
    E -->|"状态反馈"| B
~~~

这与车辆底盘内部的方向盘位置控制类似。运动学阶段复用位置伺服；若要自行实现 PD、计算力矩、重力补偿与阻抗控制，需采用匹配的力矩执行器，不能将计算力矩直接传入现有位置目标接口。

### 3. mj_forward 与 mj_step 的本质区别

| 对比 | A：直接赋值状态 | B：执行器驱动 |
| --- | --- | --- |
| 修改 | qpos | ctrl |
| 计算 | mj_forward | 反复 mj_step |
| 时间 | 不推进 | 每步增加 timestep |
| 物理过程 | 指定构型后计算派生量 | 动力学积分产生运动 |
| 适用 | FK、静态碰撞、雅可比验证 | 轨迹跟踪、动力学、控制验证 |
| 到达目标 | 直接指定位置 | 取决于执行器、控制律、负载与约束 |

~~~python
# A：直接指定 90°，用于静态验证
data.joint("joint1").qpos[0] = np.pi / 2
mujoco.mj_forward(model, data)

# B：从 home 重新初始化后，通过位置伺服驱动
data.actuator("actuator1").ctrl[0] = np.pi / 2
for _ in range(1000):
    mujoco.mj_step(model, data)
~~~

这两段应独立运行。B 中 1000 步即 2 秒物理时间，不能保证实际角恰为 90°，直接实验的是内置伺服响应。如果要验证自研控制器，需要接入闭环算法并选择匹配的执行器接口。

02 脚本在 home 保持约 1 秒，再以 3 秒的线性斜坡将目标角从 0° 增至 90°。目标位置连续，但速度在分段点跳变。03 脚本直接指定六组静态构型，每组展示约 2 秒，仿真时间始终为 0。

[交互图解第 2 节](P0_mujoco_interactive.html#servo) 使用单关节简化教学模型对比状态赋值、位置伺服以及目标与实际响应。

### 4. 物理步长、控制周期与零阶保持（ZOH）

当前物理步长 2 ms，频率 500 Hz。若控制频率 100 Hz（周期 10 ms），则每次控制更新后将当前控制量保持 5 个物理步，再读反馈并更新控制量。

$$
N_{step}=\frac{T_c}{\Delta t}=\frac{0.01}{0.002}=5
$$

~~~python
for control_index in range(num_control_cycles):
    q = data.qpos.copy()
    v = data.qvel.copy()
    u = controller(q, v)
    data.ctrl[:] = u
    for _ in range(5):
        mujoco.mj_step(model, data)
~~~

该伪代码假定控制器输出与完整 ctrl 数组维度、语义一致。零阶保持期间输入保持不变，位置、速度及力矩仍不断变化。控制周期不是仿真步长整数倍时，应明确调度策略，避免累计偏差。

Viewer、控制器、物理仿真和视觉采样等可以按不同频率调度。用[交互图解第 4 节](P0_mujoco_interactive.html#zoh) 观察控制周期与物理步进的关系。

## P0.6 MuJoCo 与 ROS 2 的关系

MuJoCo 可以独立运行。P0、正逆运动学及许多强化学习实验直接读取 qpos/qvel、进程内更新 ctrl 即可。

| 方式 | 应用 |
| --- | --- |
| MuJoCo API | 算法推导、数值验证、控制实验、RL |
| 自建 ROS 2 Bridge | 发布关节状态、时钟、传感器数据，接收命令 |
| ros2_control 适配 | MoveIt 2、标准轨迹执行、仿真硬件和真实硬件切换 |

~~~mermaid
flowchart TD
    A["MoveIt 2 / 自研规划"] --> B["JointTrajectoryController"]
    B --> C["ros2_control"]
    C <--> D["仿真硬件接口"]
    C <--> E["真机硬件接口"]
    D <--> F["MuJoCo"]
    C --> G["joint_state_broadcaster"]
    G --> H["/joint_states"]
~~~

这是后续目标架构，P0 尚未接入 ROS 2。

| 接口 | 用途 |
| --- | --- |
| /joint_states | sensor_msgs/msg/JointState，位置、速度及可用力矩反馈 |
| /clock | rosgraph_msgs/msg/Clock，配合 use_sim_time 使用仿真时钟 |
| /joint_commands | 可自定义的测试接口，非通用标准话题 |
| FollowJointTrajectory | 后续标准轨迹执行 Action |

真实系统需明确时间同步、控制接口、限位和安全机制。P0 保持纯算法仿真方式，MoveIt 2 系统集成时再引入 ROS 2，遵照 [AGENTS.md](../AGENTS.md) 的算法、仿真与接口解耦约定。

## P0.7 最新仓库复核与实验结论

### 03 静态验证逻辑

1. 加载 scene.xml，打印模型、关节、刚体及执行器参数。
2. 应用 home 关键帧，保存 qpos 独立副本。
3. 依次修改 joint1，其余关节保持 home。
4. 调用 mj_forward，读取 Joint2 世界轴、锚点及 hand 位姿。
5. 将结果与解析公式对比，断言最大分量绝对误差不超过 1e-8 且仿真时间不变化。
6. --viewer 依次展示六组构型，不调用 mj_step。

仓库 README 记载的本机结果：home 下 hand 世界位置约 [0.554499, 0, 0.624502] m，六组世界轴最大误差不超过 3.331e-16，仿真时间始终为 0，Viewer 循环展示并正常退出。01 的历史本机测试为 6 秒仿真退出码 0。

本次云端复核：基于 f2bc750 的三个 Python 脚本和原始 MJCF 文件，Python 语法检查均通过。使用 MuJoCo 3.10.0 运行 03 无窗口实验。因原始网格资源未完整传输，临时使用占位网格保留原 XML 运动学结构和几何体数量，验证脚本及坐标关系。

| Joint1（度） | 最大分量误差 | data.time（s） |
| ---: | ---: | ---: |
| -90 | 2.220e-16 | 0 |
| -45 | 3.331e-16 | 0 |
| 0 | 2.220e-16 | 0 |
| 30 | 1.110e-16 | 0 |
| 45 | 3.331e-16 | 0 |
| 90 | 2.220e-16 | 0 |

复测结果与原本机记录一致。占位网格不能用于验证真实碰撞、接触、力矩表现或渲染质量，本次未重跑完整原网格和 Viewer。仓库程序和官方模型均保持不变。

代码审阅结论：03 实现符合任务要求，无阻止进入 P1 的问题。后续通用化时，可把输出中的“位置自由度”统一称为“广义位置维度”，结合 jnt_limited 区分是否实际启用关节限位。修改 Passive Viewer 可视化选项时宜使用 viewer.lock()。这几点属于工程完善建议，无需阻塞现阶段学习。

## P0.8 重点复习清单

- [x] 理解 MJCF、MjModel、MjData、物理引擎与 Viewer 的职责。
- [x] 会操作 Viewer，显示坐标系、关节轴、控制量并施加扰动。
- [x] 区分 7 个臂关节、2 个夹爪关节与 8 个执行器。
- [x] 理解局部坐标系与世界坐标系、父子变换及固定连接。
- [x] 理解相同局部 Z 轴如何对应不同世界旋转轴。
- [x] 理解 qpos 与 ctrl、mj_forward 与 mj_step 的区别。
- [x] 会读取关节状态、世界旋转轴、hand 位姿及齐次变换。
- [x] 理解仿真步长、控制周期、仿真时间与零阶保持。
- [ ] 后续实践：力矩控制、动力学、自定义 TCP/相机、ROS 2 接入。

## 进入 P1：机械臂正运动学

P0 证明 MuJoCo 可以作为运动学的参考计算平台。P1 的重点是独立建立七轴机械臂的几何模型并数值验证：

~~~mermaid
flowchart TD
    A["相同 Panda 关节角及参考坐标系"] --> B["自主实现 FK"]
    A --> C["MuJoCo 参考计算"]
    A --> D["Pinocchio 等成熟库"]
    B --> E["位置、旋转误差对比"]
    C --> E
    D --> E
    E --> F["算法测试与复用"]
~~~

先复习旋转矩阵、四元数、齐次变换、DH/MDH，再实现 FK，与 MuJoCo 的结果进行交叉验证，最后学习成熟运动学库。MuJoCo 的内置算法可以阅读源码；实际机器人通常用独立运动学计算实现同样的映射，无需依赖完整物理引擎。成熟算法最终提炼至通用 PnC 算法库。

### 参考资料

- [PS02 README 与测试记录](../README.md)
- [PS02 协作约定](../AGENTS.md)
- [Panda MJCF](../models/franka_emika_panda/panda.xml)
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
- [MuJoCo Python API 与 Viewer](https://mujoco.readthedocs.io/en/stable/python.html)
- [MJCF XML Reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html)
- [ROS 2 Humble joint_state_broadcaster](https://control.ros.org/humble/doc/ros2_controllers/joint_state_broadcaster/doc/userdoc.html)
