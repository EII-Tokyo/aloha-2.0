#!/usr/bin/env python3
"""
Teleop main (leader sleep fix + 's'/'r' hotkeys) — FULL MODIFIED VERSION
- Fixes leader arms not returning to sleep when gravity_compensation=True or False.
- Adds hotkeys:
  * Ctrl+C -> stop WITHOUT saving, DO sleep (original behavior)
  * 'm'    -> stop WITH    saving, DO sleep (original behavior)
  * 's'    -> stop WITHOUT saving, SKIP sleep
  * 'r'    -> stop WITH    saving, SKIP sleep

Key ideas:
- After recording stops, ALWAYS switch leaders to POSITION mode and torque_on
  (after disabling gravity compensation if it was enabled).
- Before calling external sleep.py, do a final fallback that sets ALL robots to
  position+torque_on, then call sleep.py — unless SKIP_SLEEP is set.

Notes:
- sleep.py is assumed to live alongside this script, and controls all four arms.
- Keyboard listener uses cbreak to capture keys without Enter.
"""

import argparse
from aloha.real_env import get_action, make_real_env
import aloha.real_env
print(f"aloha.real_env 文件位置: {aloha.real_env.__file__}")
from aloha.robot_utils import (
    disable_gravity_compensation,
    enable_gravity_compensation,
    FOLLOWER_GRIPPER_JOINT_CLOSE,
    FOLLOWER_GRIPPER_JOINT_OPEN,
    get_arm_gripper_positions,
    ImageRecorder,
    LEADER_GRIPPER_CLOSE_THRESH,
    LEADER_GRIPPER_JOINT_MID,
    load_yaml_file,
    move_arms,
    move_grippers,
    START_ARM_POSE,
    torque_off,
    torque_on,
)
import cv2
import h5py
from interbotix_common_modules.common_robot.robot import (
    create_interbotix_global_node,
    robot_shutdown,
    robot_startup,
)
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
import numpy as np
import os
from pathlib import Path
import rclpy
import time
from typing import Dict, List
from tqdm import tqdm

# ★ 新增：信号、键盘、线程、子进程支持
import signal
import sys
import threading
import select
import termios
import tty
import subprocess

# ★ 退出事件
STOP_NO_SAVE_EVENT = threading.Event()   # 不保存
STOP_AND_SAVE_EVENT = threading.Event()  # 保存
SKIP_SLEEP_EVENT = threading.Event()     # ★ 跳过 sleep（'s' 或 'r' 设置）

# ★ 记录 robot_base（为了 sleep.py 传参）
_GLOBAL_ROBOT_BASE = None


def _run_sleep_pose():
    """
    让机器人回到 sleep 位。
    直接调用 sleep.py 脚本，附加一些可选参数；若失败打印错误。
    """
    try:
        cmd = ["python3", str(Path(__file__).resolve().parent / "sleep.py")]
        if _GLOBAL_ROBOT_BASE:
            cmd += ["-r", _GLOBAL_ROBOT_BASE]
        # 这些参数可由你的 sleep.py 选择性支持；支持则更稳
        cmd += ["--all", "--skip-gravity-compensation", "--fast-sleep"]
        print(f"[sleep] 执行 sleep 命令: {' '.join(cmd)}")
        subprocess.run(cmd, check=True)
        print("[sleep] sleep 命令执行完成")
    except Exception as ee:
        print(f"[sleep] 执行 sleep 失败：{ee}")


def _signal_handler(sig, frame):
    """Ctrl+C：不保存+执行 sleep。"""
    print("\n[Ctrl+C] 捕获到 SIGINT，准备回到 sleep 位并退出（不保存）...")
    STOP_NO_SAVE_EVENT.set()
    # 不设置 SKIP_SLEEP_EVENT，保持默认会 sleep


def _keyboard_listener():
    """终端非阻塞监听：
    - 'm' 保存并 sleep
    - 's' 不保存、不 sleep
    - 'r' 保存、不 sleep
    """
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)  # 单字符读取，无需回车
        while not STOP_NO_SAVE_EVENT.is_set() and not STOP_AND_SAVE_EVENT.is_set():
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not r:
                continue
            ch = sys.stdin.read(1).lower()
            if ch == 'm':
                print("\n[m] 保存数据、回到 sleep 位并退出...")
                STOP_AND_SAVE_EVENT.set()
                break
            elif ch == 's':
                print("\n[s] 立即停止：不保存且不回 sleep 位...")
                SKIP_SLEEP_EVENT.set()
                STOP_NO_SAVE_EVENT.set()
                break
            elif ch == 'r':
                print("\n[r] 立即停止：保存且不回 sleep 位...")
                SKIP_SLEEP_EVENT.set()
                STOP_AND_SAVE_EVENT.set()
                break
    except Exception as e:
        print(f"[keyboard] 监听异常：{e}")
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def opening_ceremony(robots: Dict[str, InterbotixManipulatorXS], gravity_compensation: bool, dt: float) -> None:
    """Move all leader-follower pairs of robots to a starting pose for demonstration."""
    leader_bots = {name: bot for name, bot in robots.items() if "leader" in name}
    follower_bots = {name: bot for name, bot in robots.items() if "follower" in name}

    pairs = []
    leader_suffixes = {name.split('_', 1)[1]: bot for name, bot in leader_bots.items()}
    follower_suffixes = {name.split('_', 1)[1]: bot for name, bot in follower_bots.items()}

    for suffix, leader_bot in leader_suffixes.items():
        if suffix in follower_suffixes:
            follower_bot = follower_suffixes.pop(suffix)
            pairs.append((leader_bot, follower_bot))
        else:
            raise ValueError(
                f"Unmatched leader suffix '{suffix}' found. Every leader should have a corresponding follower with the same suffix."
            )

    if follower_suffixes:
        unmatched_suffixes = ', '.join(follower_suffixes.keys())
        raise ValueError(
            f"Unmatched follower suffix(es) found: {unmatched_suffixes}. Every follower should have a corresponding leader with the same suffix."
        )

    if not pairs:
        raise ValueError("No valid leader-follower pairs found in the robot dictionary.")

    # follower 的 gripper 电流限额（保留你的逻辑）
    # torque_off(follower_bots['follower_right'])
    follower_bots['follower_right'].core.robot_torque_enable("single", "gripper", False)
    follower_bots['follower_right'].core.robot_set_motor_registers('single', 'gripper', 'Current_Limit', 300)
    # torque_off(follower_bots['follower_left'])
    follower_bots['follower_left'].core.robot_torque_enable("single", "gripper", False)
    follower_bots['follower_left'].core.robot_set_motor_registers('single', 'gripper', 'Current_Limit', 300)

    print("pairs:", pairs)
    for i, (leader_bot, follower_bot) in enumerate(pairs):
        print(f"Pair {i+1}: {leader_bot.core.robot_name} -> {follower_bot.core.robot_name}")

    n = 0
    for leader_bot, follower_bot in pairs:
        n += 1
        print("n:", n)
        print("leader_bot:", leader_bot.core.robot_name)
        print("follower_bot:", follower_bot.core.robot_name)

        # follower 工作模式 
        # follower_bot.core.robot_torque_enable("single", "gripper", False)
        # follower_bot.core.robot_set_motor_registers("single", "gripper", "Current_Limit", 800)
        follower_bot.core.robot_reboot_motors("single", "gripper", True)
        follower_bot.core.robot_set_operating_modes("group", "arm", "position")
        follower_bot.core.robot_set_operating_modes("single", "gripper", "current_based_position")
        

        # leader 工作模式
        leader_bot.core.robot_set_operating_modes("group", "arm", "position")
        leader_bot.core.robot_set_operating_modes("single", "gripper", "position")

        # 上扭矩
        torque_on(follower_bot)
        torque_on(leader_bot)

        # 起始位（保留你的两组启动姿态）
        START_ARM_POSE = [
            [0.0, -0.96, 1.16, 1.57, -0.0, -1.57, 0.02239, -0.02239],
            [0.0, -0.96, 1.16, 0.0, -0.0, 0.0, 0.02239, -0.02239]
        ]
        start_arm_qpos = START_ARM_POSE[n-1][:6]
        print("start_arm_qpos:", start_arm_qpos)

        # 两个臂同时搬到起始位
        move_arms(
            bot_list=[leader_bot, follower_bot],
            target_pose_list=[start_arm_qpos] * 2,
            moving_time=4.0,
            dt=dt,
        )

        # 夹爪半闭
        move_grippers(
            [leader_bot, follower_bot],
            [LEADER_GRIPPER_JOINT_MID, FOLLOWER_GRIPPER_JOINT_CLOSE],
            moving_time=0.5,
            dt=dt,
        )

    # 让 leader 的夹爪解除扭矩（演示阶段）
    for leader_bot in leader_bots.values():
        leader_bot.core.robot_torque_enable("single", "gripper", False)

    print("Close the grippers to start")
    pressed = False
    while rclpy.ok() and not pressed:
        pressed = all(
            get_arm_gripper_positions(leader_bot) < LEADER_GRIPPER_CLOSE_THRESH
            for leader_bot in leader_bots.values()
        )
        # ★ 期间也可以响应退出事件
        if STOP_NO_SAVE_EVENT.is_set() or STOP_AND_SAVE_EVENT.is_set():
            break
        time.sleep(dt / 10)

    # 根据是否开启重力补偿来设置 leader 的力学状态
    for leader_bot in leader_bots.values():
        if gravity_compensation:
            enable_gravity_compensation(leader_bot)
        else:
            torque_off(leader_bot)

    print("Started!")


def capture_one_episode(
    max_timesteps: int,
    dataset_dir: str,
    dataset_name: str,
    overwrite: bool,
    torque_base: bool = False,
    gravity_compensation: bool = False,
    config: Dict = None
) -> str:
    """
    采集一条 episode。返回值：
      - "OK"：完成并保存
      - "ABORT_SAVE"：按 m/r 触发，已保存（m 会 sleep，r 不 sleep）
      - "ABORT_NO_SAVE"：Ctrl+C 或 s 触发，不保存（Ctrl+C 会 sleep，s 不 sleep）
    """
    # GoPro gate: both USB identities and HyperSmooth before real hardware.
    import runpy as _camera_runpy
    from pathlib import Path as _CameraPath
    _verify_cameras = _camera_runpy.run_path(str(_CameraPath(__file__).resolve().with_name("eii_gopro_guard.py")))["require_off"]
    _verify_cameras()
    IS_MOBILE = config.get("base", False)
    DT = 1 / config.get("fps", 50)

    node = create_interbotix_global_node("aloha")
    env = make_real_env(
        node=node,
        setup_robots=False,
        setup_base=IS_MOBILE,
        torque_base=torque_base,
        config=config,
    )
    robot_startup(node)

    try:
        # ====== 数据文件路径准备 ======
        if not os.path.isdir(dataset_dir):
            os.makedirs(dataset_dir)
        dataset_path = os.path.join(dataset_dir, dataset_name)
        if os.path.isfile(dataset_path) and not overwrite:
            print(f"Dataset already exists at {dataset_path}\nHint: Set overwrite to True.")
            return "ABORT_NO_SAVE"

        # ====== 开场流程 ======
        opening_ceremony(env.robots, gravity_compensation=gravity_compensation, dt=DT)

        # ====== 采集循环 ======
        ts = env.reset(fake=True)
        timesteps = [ts]
        actions = []
        actual_dt_history = []
        start_time = time.time()

        for t in tqdm(range(max_timesteps)):
            if STOP_NO_SAVE_EVENT.is_set() or STOP_AND_SAVE_EVENT.is_set():
                print("\n[采集] 接收到停止请求，提前结束采集循环。")
                break
            t0 = time.time()
            action = get_action(env.robots)
            t1 = time.time()
            ts = env.step(action)
            t2 = time.time()
            timesteps.append(ts)
            actions.append(action)
            actual_dt_history.append([t0, t1, t2])
            time.sleep(max(0, DT - (time.time() - t0)))

            #print(f'current limit:{env.robots["follower_right"].core.robot_get_motor_registers("single", "gripper", "Current_Limit")}')
        print(f"Avg fps: { (len(actions)) / max(1e-6, (time.time() - start_time)) }")
        

        # ====== 采集停止后的安全处理（关键修复：确保 leader 能执行 sleep） ======
        leaders = {name: bot for name, bot in env.robots.items() if "leader" in name}
        print("[pre-sleep] leaders detected:", list(leaders.keys()) or "<NONE>")
        for name, robot in leaders.items():
            try:
                if gravity_compensation:
                    disable_gravity_compensation(robot)
                    time.sleep(0.1)
                try:
                    robot.core.robot_set_operating_modes("group", "arm", "position")
                except Exception as e:
                    print(f"[leader:{name}] set arm->position failed: {e}")
                try:
                    robot.core.robot_set_operating_modes("single", "gripper", "position")
                except Exception as e:
                    print(f"[leader:{name}] set gripper->position failed: {e}")
                try:
                    torque_on(robot)
                except Exception as e:
                    print(f"[leader:{name}] torque_on failed: {e}")
            except Exception as e:
                print(f"[leader:{name}] pre-sleep prepare error: {e}")

        # follower：确保 gripper 是 position 模式并打开
        follower_bots = {name: bot for name, bot in env.robots.items() if "follower" in name}
        for name, bot in follower_bots.items():
            try:
                bot.core.robot_set_operating_modes("single", "gripper", "position")
            except Exception as e:
                print(f"[follower:{name}] set gripper->position failed: {e}")
        try:
            move_grippers(
                list(follower_bots.values()),
                [FOLLOWER_GRIPPER_JOINT_OPEN] * len(follower_bots),
                moving_time=0.5,
                dt=DT,
            )
        except Exception as e:
            print(f"[follower] move_grippers(open) failed: {e}")

        # ====== 保存策略 ======
        if STOP_NO_SAVE_EVENT.is_set():
            print("\n[退出] 不保存数据。")
            return "ABORT_NO_SAVE"

        freq_mean = print_dt_diagnosis(actual_dt_history) if actual_dt_history else 0.0
        if not STOP_AND_SAVE_EVENT.is_set() and freq_mean < 30 and len(actions) >= 10:
            print(f"\n\nfreq_mean is {freq_mean}, lower than 30, re-collecting...\n\n")
            return "ABORT_NO_SAVE"

        # ====== 组装数据字典 ======
        data_dict = {
            "/observations/qpos": [],
            "/observations/qvel": [],
            "/observations/effort": [],
            "/action": [],
        }
        if IS_MOBILE:
            data_dict["/base_action"] = []

        camera_names = [camera["name"] for camera in config.get("cameras", {}).get("camera_instances", [])]
        if camera_names:
            for cam_name in camera_names:
                data_dict[f"/observations/images/{cam_name}"] = []

        print("start to collect data (pack into data_dict)")
        while actions:
            action = actions.pop(0)
            ts = timesteps.pop(0)
            data_dict["/observations/qpos"].append(ts.observation["qpos"])
            data_dict["/observations/qvel"].append(ts.observation["qvel"])
            data_dict["/observations/effort"].append(ts.observation["effort"])
            data_dict["/action"].append(action)
            if IS_MOBILE:
                data_dict["/base_action"].append(ts.observation.get("base_vel", [0.0, 0.0]))
            for cam_name in camera_names:
                data_dict[f"/observations/images/{cam_name}"].append(ts.observation["images"][cam_name])

        # ====== 压缩与 padding（按实际长度保存） ======
        COMPRESS = True
        compressed_len = None
        padded_size = None
        if COMPRESS and camera_names:
            t0 = time.time()
            encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 50]
            compressed_len = []
            for cam_name in camera_names:
                image_list = data_dict[f"/observations/images/{cam_name}"]
                compressed_list = []
                compressed_len.append([])
                for image in image_list:
                    result, encoded_image = cv2.imencode(".jpg", image, encode_param)
                    compressed_list.append(encoded_image)
                    compressed_len[-1].append(len(encoded_image))
                data_dict[f"/observations/images/{cam_name}"] = compressed_list
            print(f"compression: {time.time() - t0:.2f}s")

            t0 = time.time()
            compressed_len = np.array(compressed_len) if compressed_len else None
            padded_size = compressed_len.max() if compressed_len is not None and compressed_len.size else 0
            for cam_name in camera_names:
                padded_images = []
                for compressed_image in data_dict[f"/observations/images/{cam_name}"]:
                    padded_img = np.zeros(padded_size, dtype="uint8")
                    padded_img[:len(compressed_image)] = compressed_image
                    padded_images.append(padded_img)
                data_dict[f"/observations/images/{cam_name}"] = padded_images
            print(f"padding: {time.time() - t0:.2f}s")

        # ★ 关键：按实际采样长度 T 保存
        T = len(data_dict["/action"])
        total_size = 7 * len(follower_bots)

        t0 = time.time()
        with h5py.File(dataset_path + ".hdf5", "w", rdcc_nbytes=1024**2 * 2) as root:
            root.attrs["sim"] = False
            root.attrs["compress"] = COMPRESS
            obs = root.create_group("observations")
            if camera_names:
                image_group = obs.create_group("images")
                for cam_name in camera_names:
                    if COMPRESS:
                        shape = (T, padded_size if padded_size else 0)
                        dtype = "uint8"
                        chunks = (1, shape[1]) if shape[1] else None
                        _ = image_group.create_dataset(cam_name, shape, dtype=dtype, chunks=chunks)
                    else:
                        shape = (T, 480, 640, 3)
                        _ = image_group.create_dataset(cam_name, shape, dtype="uint8", chunks=(1, 480, 640, 3))

            _ = obs.create_dataset("qpos", (T, total_size))
            _ = obs.create_dataset("qvel", (T, total_size))
            _ = obs.create_dataset("effort", (T, total_size))
            _ = root.create_dataset("action", (T, total_size))

            if IS_MOBILE:
                _ = root.create_dataset("base_action", (T, 2))

            for name, array in data_dict.items():
                root[name][...] = array

            if COMPRESS and camera_names and compressed_len is not None:
                _ = root.create_dataset("compress_len", (len(camera_names), T))
                root["/compress_len"][...] = compressed_len[:, :T] if compressed_len.ndim == 2 else compressed_len

        print(f"Saving: {time.time() - t0:.1f} secs")

        return "ABORT_SAVE" if STOP_AND_SAVE_EVENT.is_set() else "OK"

    finally:
        # ====== 兜底：在真正调用 sleep.py 之前，再确保一次姿态控制的前置条件 ======
        try:
            if not SKIP_SLEEP_EVENT.is_set():
                # ★兜底：如果前面遗漏，最后再确保一次 leader/follower 都在 position 模式并上扭矩
                try:
                    all_robots = env.robots if 'env' in locals() and hasattr(env, 'robots') else {}
                    for name, bot in all_robots.items():
                        try:
                            bot.core.robot_set_operating_modes("group", "arm", "position")
                        except Exception:
                            pass
                        try:
                            bot.core.robot_set_operating_modes("single", "gripper", "position")
                        except Exception:
                            pass
                        try:
                            torque_on(bot)
                        except Exception:
                            pass
                except Exception as e:
                    print(f"[pre-sleep guard] fallback prepare failed: {e}")

                time.sleep(0.2)  # 给固件/模式切换一个稳定时间

                # 调用 sleep.py 回到 sleep 位
                _run_sleep_pose()
            else:
                print("[skip-sleep] 已按键选择跳过 sleep 流程。")
        except Exception as e:
            print(f"[sleep] 回到 sleep 位时出现异常：{e}")
        finally:
            robot_shutdown()


def check_episode_index(dataset_dir: str, episode_idx: int, data_suffix: str = "hdf5") -> bool:
    episode_file = os.path.join(dataset_dir, f"episode_{episode_idx}.{data_suffix}")
    if os.path.isfile(episode_file):
        user_input = input(
            f"Episode file '{episode_file}' already exists. Do you want to overwrite it? (y/n): "
        ).strip().lower()
        if user_input == "y":
            print(f"Overwriting episode {episode_idx}.")
            return True
        else:
            print("Not overwriting the file. Operation aborted.")
            return False
    return True


def get_auto_index(dataset_dir: str, dataset_name_prefix: str = "", data_suffix: str = "hdf5") -> int:
    max_idx = 1000
    if not os.path.isdir(dataset_dir):
        os.makedirs(dataset_dir)
    for i in range(max_idx + 1):
        episode_file = os.path.join(dataset_dir, f"{dataset_name_prefix}episode_{i}.{data_suffix}")
        if not os.path.isfile(episode_file):
            return i
    raise Exception(f"Error getting auto index, or more than {max_idx} episodes.")


def print_dt_diagnosis(actual_dt_history: List[List[float]]) -> float:
    actual_dt_history = np.array(actual_dt_history)
    get_action_time = actual_dt_history[:, 1] - actual_dt_history[:, 0]
    step_env_time = actual_dt_history[:, 2] - actual_dt_history[:, 1]
    total_time = actual_dt_history[:, 2] - actual_dt_history[:, 0]
    dt_mean = np.mean(total_time)
    freq_mean = 1 / dt_mean if dt_mean > 0 else 0.0
    print(f"Avg freq: {freq_mean:.2f} Get action: {np.mean(get_action_time):.3f} Step env: {np.mean(step_env_time):.3f}")
    return freq_mean


def debug() -> None:
    print("====== Debug mode ======")
    image_recorder = ImageRecorder(init_node=False, is_debug=True)
    while True:
        time.sleep(1)
        image_recorder.print_diagnostics()


def main(args: Dict[str, any]) -> None:
    """Main 入口：支持 Ctrl+C、m、s、r 的优雅退出。"""
    # GoPro gate: both USB identities and HyperSmooth before real hardware.
    import runpy as _camera_runpy
    from pathlib import Path as _CameraPath
    _verify_cameras = _camera_runpy.run_path(str(_CameraPath(__file__).resolve().with_name("eii_gopro_guard.py")))["require_off"]
    _verify_cameras()
    global _GLOBAL_ROBOT_BASE
    torque_base = args.get("enable_base_torque", False)
    gravity_compensation = args.get("gravity_compensation", False)
    robot_base = args.get("robot", "")
    _GLOBAL_ROBOT_BASE = robot_base

    base_path = Path(__file__).resolve().parent.parent / "config"

    config = load_yaml_file("robot", robot_base, base_path).get('robot', {})
    task_config = load_yaml_file("task", base_path=base_path)
    task = task_config["tasks"].get(args.get("task_name"))

    dataset_dir = os.path.expanduser(task.get("dataset_dir"))
    max_timesteps = task.get("episode_len")

    if args["episode_idx"] is not None:
        episode_idx = args["episode_idx"]
    else:
        episode_idx = get_auto_index(dataset_dir)

    overwrite = check_episode_index(dataset_dir=dataset_dir, episode_idx=episode_idx)
    if not overwrite:
        return

    dataset_name = f"episode_{episode_idx}"
    print(f"{dataset_name}\n")

    # ★ 注册 Ctrl+C 信号
    signal.signal(signal.SIGINT, _signal_handler)

    # ★ 启动终端键盘监听（m/s/r）
    kb_thread = threading.Thread(target=_keyboard_listener, daemon=True)
    kb_thread.start()

    # ★ 主循环：只有在“正常完成且频率过低需要重采”时才会重试；其余两种退出都直接结束
    while True:
        status = capture_one_episode(
            max_timesteps=max_timesteps,
            dataset_dir=dataset_dir,
            dataset_name=dataset_name,
            overwrite=overwrite,
            torque_base=torque_base,
            gravity_compensation=gravity_compensation,
            config=config,
        )
        if status == "OK":
            break
        elif status == "ABORT_SAVE":
            break
        elif status == "ABORT_NO_SAVE":
            break


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Launches robot teleoperation with specified parameters.")
    parser.add_argument("-t", "--task_name", action="store", type=str, help="Task name to specify the teleoperation task.", required=True)
    parser.add_argument("--episode_idx", action="store", type=int, help="Episode index to name the dataset file. Auto-generated if not provided.", default=None, required=False)
    parser.add_argument("-b", "--enable_base_torque", action="store_true", help=("Enable base torque for mobile robots during recording. Allows joystick control or other manual methods."))
    parser.add_argument("-g", "--gravity_compensation", action="store_true", help="Enable gravity compensation for leader robots at the start of teleoperation.")
    parser.add_argument("-r", "--robot", action="store", type=str, help="Robot setup configuration (e.g., aloha_solo, aloha_stationary, aloha_mobile).", required=True)

    main(vars(parser.parse_args()))