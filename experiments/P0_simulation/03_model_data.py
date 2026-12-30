#!/usr/bin/env python3
"""P0.4 读取 MjModel / MjData，并验证 joint1 转动时 joint2 世界轴的变化。"""

import argparse
import math
import os
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np


# 关节类型编号到中文说明的映射，便于教学打印
JOINT_TYPE_NAMES = {
    int(mujoco.mjtJoint.mjJNT_FREE): "free（自由关节）",
    int(mujoco.mjtJoint.mjJNT_BALL): "ball（球关节）",
    int(mujoco.mjtJoint.mjJNT_SLIDE): "slide（滑动关节）",
    int(mujoco.mjtJoint.mjJNT_HINGE): "hinge（转动关节）",
}

# 实验三、实验四使用的 joint1 角度，单位：度
JOINT1_TEST_DEGREES = [-90.0, -45.0, 0.0, 30.0, 45.0, 90.0]
AXIS_TOLERANCE = 1e-8
VIEWER_HOLD_SECONDS = 2.0


def parse_args():
    """解析命令行参数。默认只做数值实验，加上 --viewer 后循环展示构型。"""
    parser = argparse.ArgumentParser(description="读取 Panda 的 MjModel / MjData，并验证关节轴")
    parser.add_argument(
        "--viewer",
        action="store_true",
        help="打开 MuJoCo Viewer，依次展示六组 joint1 构型。",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="可视化运行时长（秒）。默认 0 表示一直循环，直到关闭窗口。",
    )
    return parser.parse_args()


def model_path():
    """返回本项目中原始 Panda 场景文件路径。"""
    return Path(__file__).resolve().parents[2] / "models" / "franka_emika_panda" / "scene.xml"


def object_name(model, obj_type, obj_id):
    """根据对象类型和编号读取名称；若模型未命名则给出占位字符串。"""
    name = mujoco.mj_id2name(model, obj_type, obj_id)
    return name if name is not None else f"<unnamed_{obj_id}>"


def joint_id_by_name(model, name):
    """通过名称获取关节 ID。关节 ID 不能直接当作 qpos 下标使用。"""
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if joint_id < 0:
        raise ValueError(f"找不到关节: {name}")
    return joint_id


def body_id_by_name(model, name):
    """通过名称获取刚体 ID。"""
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    if body_id < 0:
        raise ValueError(f"找不到刚体: {name}")
    return body_id


def apply_home_keyframe(model, data):
    """加载模型自带 home 关键帧，并调用 mj_forward 更新派生量。"""
    home_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if home_id < 0:
        raise RuntimeError("模型中没有 home 关键帧")

    # 只改仿真数据，不改原始模型文件
    mujoco.mj_resetDataKeyframe(model, data, home_id)
    # mj_forward 根据当前 qpos / qvel 计算位置、速度、加速度等派生量，不推进仿真时间
    mujoco.mj_forward(model, data)


def homogeneous_matrix(position, rotation_flat):
    """由世界位置和 3x3 旋转矩阵组成 4x4 齐次变换矩阵。"""
    transform = np.eye(4)
    # data.xmat 是长度为 9 的行优先数组，需要 reshape 成 3x3
    transform[:3, :3] = np.asarray(rotation_flat, dtype=float).reshape(3, 3)
    transform[:3, 3] = np.asarray(position, dtype=float)
    return transform


def print_experiment_1(model):
    """实验一：读取模型本身的规模、关节、刚体和执行器参数。"""
    print("=" * 72)
    print("实验一：模型参数读取")
    print("=" * 72)
    print(f"nq（位置自由度）     : {model.nq}")
    print(f"nv（速度自由度）     : {model.nv}")
    print(f"nu（执行器数量）     : {model.nu}")
    print(f"njnt（关节数量）     : {model.njnt}")
    print(f"nbody（刚体数量）    : {model.nbody}")
    print(f"ngeom（几何体数量）  : {model.ngeom}")
    print(f"nsite（站点数量）    : {model.nsite}")
    print(f"nsensor（传感器数量）: {model.nsensor}")

    timestep = float(model.opt.timestep)
    print(f"物理仿真时间步长     : {timestep:.6f} s")
    print(f"对应仿真频率         : {1.0 / timestep:.1f} Hz")

    print("\n全部关节：")
    for joint_id in range(model.njnt):
        name = object_name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        joint_type = JOINT_TYPE_NAMES.get(int(model.jnt_type[joint_id]), str(model.jnt_type[joint_id]))
        # model.jnt_axis 是关节在所属刚体局部坐标系中的运动轴
        local_axis = model.jnt_axis[joint_id].copy()
        joint_range = model.jnt_range[joint_id].copy()
        print(
            f"  ID={joint_id:2d}  {name:16s}  类型={joint_type:16s}  "
            f"局部轴={np.array2string(local_axis, precision=4, suppress_small=True)}  "
            f"限位=[{joint_range[0]: .4f}, {joint_range[1]: .4f}]"
        )

    print("\n全部刚体：")
    for body_id in range(model.nbody):
        name = object_name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        parent_id = int(model.body_parentid[body_id])
        parent_name = object_name(model, mujoco.mjtObj.mjOBJ_BODY, parent_id)
        mass = float(model.body_mass[body_id])
        print(
            f"  ID={body_id:2d}  {name:16s}  父刚体={parent_name:16s}  质量={mass:.6f} kg"
        )

    print("\n全部执行器：")
    for actuator_id in range(model.nu):
        name = object_name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
        ctrl_range = model.actuator_ctrlrange[actuator_id].copy()
        print(
            f"  ID={actuator_id:2d}  {name:16s}  "
            f"控制范围=[{ctrl_range[0]: .4f}, {ctrl_range[1]: .4f}]"
        )


def print_experiment_2(model, data):
    """实验二：读取 home 状态下的 MjData，以及关节轴和 hand 位姿。"""
    print("\n" + "=" * 72)
    print("实验二：home 状态读取")
    print("=" * 72)

    # data.qpos 等字段是指向内部缓冲区的视图，打印或保存时需要 copy
    print("data.qpos =")
    print(f"  {data.qpos.copy()}")
    print("data.qvel =")
    print(f"  {data.qvel.copy()}")
    print("data.qacc =")
    print(f"  {data.qacc.copy()}")
    print("data.ctrl =")
    print(f"  {data.ctrl.copy()}")
    print("data.qfrc_actuator =")
    print(f"  {data.qfrc_actuator.copy()}")
    print(f"data.time = {data.time:.6f} s")

    print("\n全部关节的世界坐标系锚点和运动轴：")
    for joint_id in range(model.njnt):
        name = object_name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        world_anchor = data.xanchor[joint_id].copy()
        world_axis = data.xaxis[joint_id].copy()
        print(
            f"  {name:16s}  锚点={np.array2string(world_anchor, precision=6, suppress_small=True)}  "
            f"世界轴={np.array2string(world_axis, precision=6, suppress_small=True)}"
        )

    hand_id = body_id_by_name(model, "hand")
    hand_pos = data.xpos[hand_id].copy()
    hand_quat = data.xquat[hand_id].copy()
    hand_mat = data.xmat[hand_id].copy().reshape(3, 3)
    hand_transform = homogeneous_matrix(hand_pos, data.xmat[hand_id].copy())

    print("\nhand 的世界位姿：")
    print(f"  位置 xpos     = {np.array2string(hand_pos, precision=6, suppress_small=True)}")
    print(f"  四元数 xquat  = {np.array2string(hand_quat, precision=6, suppress_small=True)}")
    print("  旋转矩阵 xmat =")
    print(np.array2string(hand_mat, precision=6, suppress_small=True))
    print("  4x4 齐次变换矩阵 =")
    print(np.array2string(hand_transform, precision=6, suppress_small=True))


def set_joint1_keep_home(model, data, home_qpos, theta_rad):
    """保持 home 构型，只修改 joint1 的 qpos，然后做一次前向运动学计算。"""
    # 先把 home 姿态整段写回 qpos，避免上一次实验残留
    data.qpos[:] = home_qpos
    joint1_id = joint_id_by_name(model, "joint1")
    # 关节 ID 与 qpos 下标不是同一个概念，必须通过 jnt_qposadr 查找
    qpos_adr = int(model.jnt_qposadr[joint1_id])
    data.qpos[qpos_adr] = theta_rad
    mujoco.mj_forward(model, data)


def print_experiment_3(model, data, home_qpos):
    """实验三：改变 joint1，验证 joint2 世界旋转轴的理论公式。"""
    print("\n" + "=" * 72)
    print("实验三：关节旋转轴验证")
    print("=" * 72)
    print("保持其他关节处于 home 状态，只修改 joint1 的 qpos，并调用 mj_forward。")
    print("理论世界轴公式：[-sin(theta1), cos(theta1), 0]")
    print(f"断言容差：{AXIS_TOLERANCE:.1e}")

    joint2_id = joint_id_by_name(model, "joint2")
    hand_id = body_id_by_name(model, "hand")
    start_time = float(data.time)

    for degree in JOINT1_TEST_DEGREES:
        theta = math.radians(degree)
        set_joint1_keep_home(model, data, home_qpos, theta)

        local_axis = model.jnt_axis[joint2_id].copy()
        world_axis = data.xaxis[joint2_id].copy()
        world_anchor = data.xanchor[joint2_id].copy()
        hand_pos = data.xpos[hand_id].copy()
        theory_axis = np.array([-math.sin(theta), math.cos(theta), 0.0])
        axis_error = world_axis - theory_axis
        max_abs_error = float(np.max(np.abs(axis_error)))

        print(f"\njoint1 = {degree:6.1f} deg ({theta: .6f} rad)")
        print(f"  joint2 局部旋转轴     : {np.array2string(local_axis, precision=8, suppress_small=True)}")
        print(f"  joint2 世界旋转轴     : {np.array2string(world_axis, precision=8, suppress_small=True)}")
        print(f"  joint2 理论世界轴     : {np.array2string(theory_axis, precision=8, suppress_small=True)}")
        print(f"  轴误差                : {np.array2string(axis_error, precision=3, suppress_small=False)}")
        print(f"  最大绝对误差          : {max_abs_error:.3e}")
        print(f"  joint2 世界锚点位置   : {np.array2string(world_anchor, precision=6, suppress_small=True)}")
        print(f"  hand 世界位置         : {np.array2string(hand_pos, precision=6, suppress_small=True)}")
        print(f"  当前仿真时间          : {data.time:.6f} s")

        if max_abs_error > AXIS_TOLERANCE:
            raise AssertionError(
                f"joint1={degree} deg 时，joint2 世界轴误差 {max_abs_error:.3e} 超过容差 {AXIS_TOLERANCE:.1e}"
            )
        if abs(float(data.time) - start_time) > 0.0:
            raise AssertionError("静态验证过程中仿真时间发生了变化，说明误调用了 mj_step")

    print("\n实验三通过：六组角度下 joint2 世界轴均与理论值一致，仿真时间保持不变。")


def wait_for_viewer_threads(previous_threads):
    """等待 Viewer 渲染线程退出，避免窗口关闭后进程立刻结束。"""
    current = threading.current_thread()
    for thread in threading.enumerate():
        if thread is current or thread in previous_threads:
            continue
        thread.join(timeout=10.0)


def enable_default_frames(viewer):
    """默认打开刚体坐标系和关节轴显示。"""
    viewer.opt.frame = mujoco.mjtFrame.mjFRAME_BODY
    viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = True


def run_viewer(model, data, home_qpos, duration):
    """实验四：循环展示六组静态构型，不调用 mj_step。"""
    print("\n" + "=" * 72)
    print("实验四：可视化验证")
    print("=" * 72)
    print("依次展示六组 joint1 构型，每组保持约 2 秒。关闭窗口后结束。")
    print("显示过程只调用 mj_forward 和 viewer.sync，不推进物理仿真。")

    if not os.environ.get("DISPLAY"):
        raise RuntimeError(
            "当前环境没有 DISPLAY，无法打开 MuJoCo Viewer。"
            "请在启动 Docker 时传入 -e DISPLAY=\"$DISPLAY\"，并挂载 /tmp/.X11-unix。"
        )

    previous_threads = set(threading.enumerate())
    wall_start = time.time()
    pose_index = 0

    with mujoco.viewer.launch_passive(model, data) as viewer:
        enable_default_frames(viewer)

        while viewer.is_running():
            degree = JOINT1_TEST_DEGREES[pose_index]
            theta = math.radians(degree)
            set_joint1_keep_home(model, data, home_qpos, theta)
            print(f"当前展示 joint1 = {degree:.1f} deg，仿真时间 = {data.time:.6f} s")

            hold_start = time.time()
            reached_duration = False
            while viewer.is_running() and (time.time() - hold_start) < VIEWER_HOLD_SECONDS:
                # 静态展示：同步当前构型到窗口，不调用 mj_step
                viewer.sync()
                time.sleep(0.02)

                if duration > 0.0 and (time.time() - wall_start) >= duration:
                    print(f"已达到设定时长 {duration:.1f} s，结束可视化。")
                    reached_duration = True
                    break

            if reached_duration or (not viewer.is_running()):
                break

            pose_index = (pose_index + 1) % len(JOINT1_TEST_DEGREES)

    wait_for_viewer_threads(previous_threads)
    print(f"可视化结束，最终仿真时间 data.time = {data.time:.3f} s")


def main():
    args = parse_args()
    xml_path = model_path()
    if not xml_path.is_file():
        raise FileNotFoundError(f"找不到模型文件: {xml_path}")

    print(f"加载模型文件: {xml_path}")
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    print_experiment_1(model)

    apply_home_keyframe(model, data)
    # 保存 home 关节位置的独立副本，后续改 qpos 时不会被视图联动改掉
    home_qpos = data.qpos.copy()
    print_experiment_2(model, data)
    print_experiment_3(model, data, home_qpos)

    if args.viewer:
        run_viewer(model, data, home_qpos, args.duration)
    else:
        print("\n未开启 --viewer，数值实验结束。")


if __name__ == "__main__":
    main()
