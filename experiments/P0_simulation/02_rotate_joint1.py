#!/usr/bin/env python3
"""先打开窗口显示 home 姿态，再把 Panda 的 joint1 逐渐转到 90 度。"""

import argparse
import threading
import time
from pathlib import Path

import numpy as np
import mujoco
import mujoco.viewer


HOLD_HOME_SECONDS = 1.0
MOVE_SECONDS = 3.0
TARGET_DEG = 90.0
SETTLE_DEG = 0.5


def parse_args():
    parser = argparse.ArgumentParser(description="先开窗口，再把 Panda joint1 转到 90 度")
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="仿真运行时长（秒）。默认 0 表示一直运行，直到关闭可视化窗口。",
    )
    return parser.parse_args()


def wait_for_viewer_threads(previous_threads):
    """等待 Viewer 渲染线程退出，避免窗口关闭后进程立刻结束。"""
    current = threading.current_thread()
    for thread in threading.enumerate():
        if thread is current or thread in previous_threads:
            continue
        thread.join(timeout=10.0)


def print_joint2_info(model, data, joint2_id, title):
    print(title)
    print("  局部旋转轴:", model.jnt_axis[joint2_id])
    print("  世界旋转轴:", data.xaxis[joint2_id])
    print("  世界锚点位置:", data.xanchor[joint2_id])


def main():
    args = parse_args()
    xml_path = Path(__file__).resolve().parents[2] / "models" / "franka_emika_panda" / "scene.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    # 先进入 home 姿态，避免默认零位超出 joint4 限位
    home_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(model, data, home_id)
    mujoco.mj_forward(model, data)

    # 获取关节 ID
    joint1_id = model.joint("joint1").id
    joint2_id = model.joint("joint2").id

    # 获取 joint1 在 qpos 中的索引
    qpos_id = model.jnt_qposadr[joint1_id]
    start_angle = float(data.qpos[qpos_id])
    target_angle = float(np.deg2rad(TARGET_DEG))

    print(f"开窗前 joint1 当前角度(度): {np.rad2deg(start_angle):.2f}")
    print_joint2_info(model, data, joint2_id, "home 姿态下的 joint2：")

    print("\n先打开 MuJoCo Viewer，显示 home 姿态。")
    print(f"{HOLD_HOME_SECONDS:.0f} 秒后开始把 joint1 转到 {TARGET_DEG:.0f} 度。")
    wall_start = time.time()
    previous_threads = set(threading.enumerate())
    printed_after_move = False

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            wall_elapsed = time.time() - wall_start

            # 窗口打开后，再逐渐修改目标角，这样能看到转动过程
            if wall_elapsed <= HOLD_HOME_SECONDS:
                desired_angle = start_angle
            elif wall_elapsed <= HOLD_HOME_SECONDS + MOVE_SECONDS:
                ratio = (wall_elapsed - HOLD_HOME_SECONDS) / MOVE_SECONDS
                desired_angle = start_angle + ratio * (target_angle - start_angle)
            else:
                desired_angle = target_angle

            # 位置执行器跟踪目标角；不要在开窗前直接把 qpos 写成 90 度
            data.actuator("actuator1").ctrl[0] = desired_angle

            while data.time < wall_elapsed:
                mujoco.mj_step(model, data)
                if data.time - wall_elapsed > 0.05:
                    break

            viewer.sync()

            current_deg = float(np.rad2deg(data.qpos[qpos_id]))
            settled = abs(current_deg - TARGET_DEG) <= SETTLE_DEG
            if (not printed_after_move) and wall_elapsed >= HOLD_HOME_SECONDS + MOVE_SECONDS and settled:
                mujoco.mj_forward(model, data)
                print(f"\n转动结束，joint1 当前角度(度): {current_deg:.2f}")
                print_joint2_info(model, data, joint2_id, "转到 90 度后的 joint2：")
                printed_after_move = True

            ahead = data.time - (time.time() - wall_start)
            if ahead > 0:
                time.sleep(ahead)

            if args.duration > 0.0 and (time.time() - wall_start) >= args.duration:
                print(f"已达到设定时长 {args.duration:.1f} s，结束仿真。")
                break

    wait_for_viewer_threads(previous_threads)
    print(f"仿真结束，joint1 当前角度(度): {np.rad2deg(data.qpos[qpos_id]):.2f}")


if __name__ == "__main__":
    main()
