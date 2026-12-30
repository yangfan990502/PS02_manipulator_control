#!/usr/bin/env python3
"""P0.1 加载 Franka Panda 模型，打印基本信息，并启动 MuJoCo 可视化仿真。"""

import argparse
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer


# 关节类型编号到中文说明的映射，便于教学打印
JOINT_TYPE_NAMES = {
    int(mujoco.mjtJoint.mjJNT_FREE): "free（自由关节）",
    int(mujoco.mjtJoint.mjJNT_BALL): "ball（球关节）",
    int(mujoco.mjtJoint.mjJNT_SLIDE): "slide（滑动关节）",
    int(mujoco.mjtJoint.mjJNT_HINGE): "hinge（转动关节）",
}

# 机械臂 7 个转动关节，以及夹爪 2 个滑动关节
ARM_JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]
GRIPPER_JOINT_NAMES = ["finger_joint1", "finger_joint2"]


def parse_args():
    """解析命令行参数。默认一直运行，直到关闭可视化窗口。"""
    parser = argparse.ArgumentParser(description="加载 Franka Panda 并启动 MuJoCo 仿真")
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="仿真运行时长（秒）。默认 0 表示一直运行，直到关闭可视化窗口。",
    )
    return parser.parse_args()


def model_path():
    """返回本项目中原始 Panda 场景文件路径。"""
    return Path(__file__).resolve().parents[2] / "models" / "franka_emika_panda" / "scene.xml"


def object_name(model, obj_type, obj_id):
    """根据对象类型和编号读取名称；若模型未命名则给出占位字符串。"""
    name = mujoco.mj_id2name(model, obj_type, obj_id)
    return name if name is not None else f"<unnamed_{obj_id}>"


def print_model_info(model, data):
    """打印 MuJoCo 版本、模型规模、关节、执行器和初始状态。"""
    print("=" * 64)
    print("Franka Panda 模型基本信息")
    print("=" * 64)
    print(f"MuJoCo 版本          : {mujoco.__version__}")
    print(f"仿真时间步长         : {model.opt.timestep:.6f} s")
    print(f"nq（位置自由度）     : {model.nq}")
    print(f"nv（速度自由度）     : {model.nv}")
    print(f"nu（执行器数量）     : {model.nu}")
    print(f"njnt（关节数量）     : {model.njnt}")
    print(f"nkey（关键帧数量）   : {model.nkey}")

    print("\n全部关节名称及类型：")
    for joint_id in range(model.njnt):
        name = object_name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        joint_type = JOINT_TYPE_NAMES.get(int(model.jnt_type[joint_id]), str(model.jnt_type[joint_id]))
        qpos_adr = int(model.jnt_qposadr[joint_id])
        joint_range = model.jnt_range[joint_id]
        group = "机械臂" if name in ARM_JOINT_NAMES else "夹爪" if name in GRIPPER_JOINT_NAMES else "其他"
        print(
            f"  [{joint_id}] {name:16s}  类型={joint_type:16s}  "
            f"分组={group:4s}  qpos[{qpos_adr}]={data.qpos[qpos_adr]: .5f}  "
            f"范围=[{joint_range[0]: .4f}, {joint_range[1]: .4f}]"
        )

    print("\n全部执行器名称：")
    for actuator_id in range(model.nu):
        name = object_name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
        ctrl_range = model.actuator_ctrlrange[actuator_id]
        group = "夹爪" if name == "actuator8" else "机械臂"
        print(
            f"  [{actuator_id}] {name:16s}  分组={group:4s}  "
            f"ctrl={data.ctrl[actuator_id]: .5f}  "
            f"范围=[{ctrl_range[0]: .4f}, {ctrl_range[1]: .4f}]"
        )

    print("\n模型加载后的默认关节状态 data.qpos：")
    print(f"  {data.qpos.copy()}")
    print("模型加载后的默认关节速度 data.qvel：")
    print(f"  {data.qvel.copy()}")
    print("模型加载后的默认执行器输入 data.ctrl：")
    print(f"  {data.ctrl.copy()}")


def check_default_state(model, data):
    """检查默认关节状态和执行器输入是否落在合法范围内。"""
    print("\n默认状态检查：")
    problems = []

    for joint_id in range(model.njnt):
        name = object_name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        qpos_adr = int(model.jnt_qposadr[joint_id])
        qpos = float(data.qpos[qpos_adr])
        if model.jnt_limited[joint_id]:
            low, high = model.jnt_range[joint_id]
            if qpos < low or qpos > high:
                problems.append(
                    f"关节 {name} 的默认位置 {qpos:.5f} 超出范围 [{low:.4f}, {high:.4f}]"
                )

    for actuator_id in range(model.nu):
        name = object_name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
        ctrl = float(data.ctrl[actuator_id])
        if model.actuator_ctrllimited[actuator_id]:
            low, high = model.actuator_ctrlrange[actuator_id]
            if ctrl < low or ctrl > high:
                problems.append(
                    f"执行器 {name} 的默认输入 {ctrl:.5f} 超出范围 [{low:.4f}, {high:.4f}]"
                )

    if problems:
        for item in problems:
            print(f"  [不合理] {item}")
        print("  说明：原始 XML 未被修改。启动仿真前将改用模型自带的 home 关键帧。")
    else:
        print("  默认关节状态和执行器输入均在合法范围内。")

    return problems


def apply_home_keyframe(model, data):
    """使用模型自带 home 关键帧，避免默认零位导致启动时异常运动。"""
    home_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if home_id < 0:
        print("\n未找到 home 关键帧，继续使用模型默认状态。")
        return False

    # 只改仿真数据，不改原始模型文件
    mujoco.mj_resetDataKeyframe(model, data, home_id)
    mujoco.mj_forward(model, data)

    print("\n已应用模型自带 home 关键帧，作为本次仿真初始状态：")
    print(f"  data.qpos = {data.qpos.copy()}")
    print(f"  data.ctrl = {data.ctrl.copy()}")
    print("  其中前 7 维对应机械臂关节，后 2 维对应夹爪手指；")
    print("  执行器 actuator1~actuator7 为机械臂位置控制，actuator8 为夹爪开合控制。")
    return True


def wait_for_viewer_threads(previous_threads):
    """等待 Viewer 渲染线程退出，避免窗口关闭后进程立刻结束。"""
    # Linux 下 launch_passive 会在后台线程中运行 GLFW。
    # 若主线程在渲染线程结束前退出，解释器清理阶段可能卡住或异常退出。
    current = threading.current_thread()
    for thread in threading.enumerate():
        if thread is current or thread in previous_threads:
            continue
        thread.join(timeout=10.0)


def run_simulation(model, data, duration):
    """打开 Viewer，循环步进仿真，并尽量按实际时间运行。"""
    print("\n启动 MuJoCo Viewer。关闭窗口后仿真结束。")
    wall_start = time.time()
    previous_threads = set(threading.enumerate())

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            wall_elapsed = time.time() - wall_start

            # 若可视化刷新慢于物理步长，则连续步进，使仿真时间跟上实际时间
            while data.time < wall_elapsed:
                mujoco.mj_step(model, data)
                # 防止单帧追赶过多，造成窗口卡顿
                if data.time - wall_elapsed > 0.05:
                    break

            # 把最新状态同步到可视化窗口
            viewer.sync()

            # 若仿真已经超前于实际时间，则休眠等待
            ahead = data.time - (time.time() - wall_start)
            if ahead > 0:
                time.sleep(ahead)

            if duration > 0.0 and (time.time() - wall_start) >= duration:
                print(f"已达到设定时长 {duration:.1f} s，结束仿真。")
                break

    wait_for_viewer_threads(previous_threads)
    print(f"仿真结束，最终仿真时间 data.time = {data.time:.3f} s")


def main():
    args = parse_args()
    xml_path = model_path()
    if not xml_path.is_file():
        raise FileNotFoundError(f"找不到模型文件: {xml_path}")

    print(f"加载模型文件: {xml_path}")

    # 创建 MjModel（模型描述）和 MjData（仿真状态）
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    print_model_info(model, data)
    check_default_state(model, data)
    apply_home_keyframe(model, data)
    run_simulation(model, data, args.duration)


if __name__ == "__main__":
    main()
