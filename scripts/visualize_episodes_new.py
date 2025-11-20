#!/usr/bin/env python3
import argparse
import os
from pathlib import Path
import re

import cv2
import h5py
import matplotlib.pyplot as plt
import numpy as np
import yaml

from aloha.robot_utils import (
    JOINT_NAMES,
    load_yaml_file
)

STATE_NAMES = JOINT_NAMES + ['gripper']
BASE_STATE_NAMES = ['linear_vel', 'angular_vel']


# =========================
# HDF5 读取（默认不加载图片）
# =========================
def load_hdf5(dataset_dir, dataset_name, is_mobile, load_images=False):
    dataset_path = os.path.join(dataset_dir, dataset_name + '.hdf5')
    if not os.path.isfile(dataset_path):
        print(f'Dataset does not exist at \n{dataset_path}\n')
        exit()

    image_dict = None
    with h5py.File(dataset_path, 'r') as root:
        compressed = bool(root.attrs.get('compress', False))
        qpos = root['/observations/qpos'][()]
        qvel = root['/observations/qvel'][()]
        effort = root['/observations/effort'][()] if 'effort' in root else None
        action = root['/action'][()]
        base_action = root['/base_action'][()] if is_mobile else None

        if load_images and '/observations/images' in root:
            image_dict = {}
            for cam_name in root['/observations/images'].keys():
                image_dict[cam_name] = root[f'/observations/images/{cam_name}'][()]

    return qpos, qvel, effort, action, base_action, image_dict, dataset_path, compressed


# =========================
# 流式视频导出（核心：逐帧）
# =========================
def _open_writer(video_path, fps, frame_size):
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    writer = cv2.VideoWriter(video_path, fourcc, max(1, int(fps)), frame_size)
    if not writer.isOpened():
        raise RuntimeError(f"Failed to open VideoWriter for {video_path}")
    return writer


def _add_segment_suffix(path: str, idx: int):
    stem, ext = os.path.splitext(path)
    return f"{stem}_part{idx:03d}{ext}"


def export_episode_streamed(
    dataset_path: str,
    video_path: str,
    mode: str = "separate",          # "tiled" 或 "separate"
    fps: float = 30.0,
    step: int = 1,                    # 1=全帧
    segment_minutes: int | None = None,
):
    with h5py.File(dataset_path, 'r') as f:
        if '/observations/images' not in f:
            print(f"[Skip] No images in {dataset_path}")
            return
        images_grp = f['/observations/images']
        cam_names = list(images_grp.keys())
        if len(cam_names) == 0:
            print(f"[Skip] No cameras in {dataset_path}")
            return

        compressed = bool(f.attrs.get('compress', False))
        n_frames = images_grp[cam_names[0]].shape[0]

        # 读首帧确定尺寸
        first_imgs = []
        for cam in cam_names:
            arr0 = images_grp[cam][0]
            img0 = cv2.imdecode(arr0, 1) if compressed else arr0  # BGR
            first_imgs.append(img0)

        # 初始化 writer(s)
        writers = {}
        seg_idx = 0
        frames_per_segment = None
        if segment_minutes is not None:
            frames_per_segment = int(segment_minutes * 60 * fps)

        def close_writers():
            for w in writers.values():
                w.release()
            writers.clear()

        def open_writers_for_segment(seg_idx_local: int):
            close_writers()
            if mode == "tiled":
                h, w, _ = first_imgs[0].shape
                total_w = w * len(cam_names)
                out_path = _add_segment_suffix(video_path, seg_idx_local) if frames_per_segment else video_path
                writers['tiled'] = _open_writer(out_path, fps, (total_w, h))
            else:  # separate
                for cam, img0 in zip(cam_names, first_imgs):
                    h, w, _ = img0.shape
                    stem, _ = os.path.splitext(video_path)
                    base = f"{stem}_{cam}.mp4"
                    out_path = _add_segment_suffix(base, seg_idx_local) if frames_per_segment else base
                    writers[cam] = _open_writer(out_path, fps, (w, h))

        open_writers_for_segment(seg_idx)
        written_in_this_segment = 0

        # 逐帧写
        for t in range(0, n_frames, step):
            imgs = []
            for cam in cam_names:
                arr = images_grp[cam][t]
                img = cv2.cvtColor(cv2.imdecode(arr, 1), cv2.COLOR_BGR2RGB) if compressed else arr  # BGR
                imgs.append(img)

            if mode == "tiled":
                # 横向拼接（要求各相机分辨率一致）
                frame = np.concatenate(imgs, axis=1)
                writers['tiled'].write(frame)
            else:
                for cam, img in zip(cam_names, imgs):
                    writers[cam].write(img)

            written_in_this_segment += 1
            if frames_per_segment and written_in_this_segment >= frames_per_segment:
                seg_idx += 1
                open_writers_for_segment(seg_idx)
                written_in_this_segment = 0

        close_writers()
        print(f"[OK] Exported video(s) for {os.path.basename(dataset_path)}")


# =========================
# 可视化（你的原逻辑）
# =========================
def visualize_joints(qpos_list,
                     command_list,
                     plot_path=None,
                     ylim=None,
                     label_overwrite=None,
                     config: dict = {},
                     ):
    if label_overwrite:
        label1, label2 = label_overwrite
    else:
        label1, label2 = 'State', 'Command'

    qpos = np.array(qpos_list)  # ts, dim
    command = np.array(command_list)
    num_ts, num_dim = qpos.shape
    fig, axs = plt.subplots(num_dim, 1, figsize=(8, 2 * num_dim))

    leader_robots = {arm['name']: arm for arm in config.get('leader_arms', [])}
    follower_robots = {arm['name']: arm for arm in config.get('follower_arms', [])}

    valid_suffixes = []
    for leader_name in leader_robots.keys():
        suffix = leader_name.split('_', 1)[1]
        if f"follower_{suffix}" in follower_robots:
            valid_suffixes.append(suffix)

    all_names = [f"{name}_{suffix}" for suffix in valid_suffixes for name in STATE_NAMES]
    # 防止名字不足
    if len(all_names) < num_dim:
        all_names += [f"dim_{i}" for i in range(len(all_names), num_dim)]

    for dim_idx in range(num_dim):
        ax = axs[dim_idx]
        ax.plot(qpos[:, dim_idx], label=label1)
        ax.plot(command[:, dim_idx], label=label2)
        ax.set_title(f'Joint {dim_idx}: {all_names[dim_idx]}')
        if ylim:
            ax.set_ylim(ylim)
        ax.legend()

    plt.tight_layout()
    plt.savefig(plot_path)
    print(f'Saved qpos plot to: {plot_path}')
    plt.close()


def visualize_single(efforts_list, label, plot_path=None, ylim=None, label_overwrite=None, config: dict = {}):
    efforts = np.array(efforts_list)  # ts, dim
    num_ts, num_dim = efforts.shape
    fig, axs = plt.subplots(num_dim, 1, figsize=(8, 2 * num_dim))

    leader_robots = {arm['name']: arm for arm in config.get('leader_arms', [])}
    follower_robots = {arm['name']: arm for arm in config.get('follower_arms', [])}

    valid_suffixes = []
    for leader_name in leader_robots.keys():
        suffix = leader_name.split('_', 1)[1]
        if f"follower_{suffix}" in follower_robots:
            valid_suffixes.append(suffix)

    all_names = [f"{name}_{suffix}" for suffix in valid_suffixes for name in STATE_NAMES]
    if len(all_names) < num_dim:
        all_names += [f"dim_{i}" for i in range(len(all_names), num_dim)]

    for dim_idx in range(num_dim):
        ax = axs[dim_idx]
        ax.plot(efforts[:, dim_idx], label=label)
        ax.set_title(f'Joint {dim_idx}: {all_names[dim_idx]}')
        if ylim:
            ax.set_ylim(ylim)
        ax.legend()

    plt.tight_layout()
    plt.savefig(plot_path)
    print(f'Saved effort plot to: {plot_path}')
    plt.close()


def visualize_base(readings, plot_path=None):
    readings = np.array(readings)  # ts, dim
    num_ts, num_dim = readings.shape
    fig, axs = plt.subplots(num_dim, 1, figsize=(8, 2 * num_dim))

    all_names = BASE_STATE_NAMES
    for dim_idx in range(num_dim):
        ax = axs[dim_idx]
        ax.plot(readings[:, dim_idx], label='raw')
        ax.plot(np.convolve(readings[:, dim_idx], np.ones(20)/20, mode='same'), label='smoothed_20')
        ax.plot(np.convolve(readings[:, dim_idx], np.ones(10)/10, mode='same'), label='smoothed_10')
        ax.plot(np.convolve(readings[:, dim_idx], np.ones(5)/5, mode='same'), label='smoothed_5')
        title = all_names[dim_idx] if dim_idx < len(all_names) else f"dim_{dim_idx}"
        ax.set_title(f'Joint {dim_idx}: {title}')
        ax.legend()

    plt.tight_layout()
    plt.savefig(plot_path)
    print(f'Saved effort plot to: {plot_path}')
    plt.close()


# =========================
# 批量导出
# =========================
EP_RE = re.compile(r'(mirror_)?episode_(\d+)\.hdf5$')

def export_all_episodes(
    dataset_dir: str,
    robot_base: str,
    mode: str = "separate",
    step: int = 1,
    segment_minutes: int | None = None,
):
    base_path = Path(__file__).resolve().parent.parent / "config"
    config = load_yaml_file('robot', robot_base, base_path).get('robot', {})
    fps = config.get('fps', 50)
    dt = 1 / fps

    for name in sorted(os.listdir(dataset_dir)):
        if name.endswith('.hdf5') and EP_RE.search(name):
            ep_name = name[:-5]
            dataset_path = os.path.join(dataset_dir, name)
            video_path = os.path.join(dataset_dir, ep_name + '_video.mp4')
            try:
                export_episode_streamed(
                    dataset_path,
                    video_path,
                    mode=mode,
                    fps=fps,
                    step=step,
                    segment_minutes=segment_minutes
                )
            except Exception as e:
                print(f"[ERR] {name}: {e}")


# =========================
# 主流程
# =========================
def main(args):
    dataset_dir = args['dataset_dir']
    episode_idx = args.get('episode_idx')
    robot_base = args['robot']
    ismirror = args['ismirror']
    no_video = args.get('no_video', False)
    mode = args.get('mode', 'separate')
    step = args.get('step', 1)
    segment_minutes = args.get('segment_minutes', None)

    base_path = Path(__file__).resolve().parent.parent / "config"
    config = load_yaml_file('robot', robot_base, base_path).get('robot', {})
    is_mobile = bool(config.get('base', False))
    dt = 1 / config.get('fps', 50)
    fps = 1 / dt

    # 批量导出
    if args.get('all', False):
        if not no_video:
            export_all_episodes(
                dataset_dir=dataset_dir,
                robot_base=robot_base,
                mode=mode,
                step=step,
                segment_minutes=segment_minutes
            )
        print("[OK] All episodes processed.")
        return

    # 单个 episode
    dataset_name = f'{"mirror_" if ismirror else ""}episode_{episode_idx}'
    qpos, _, _, action, base_action, _, dataset_path, compressed = load_hdf5(
        dataset_dir, dataset_name, is_mobile, load_images=False
    )
    print('hdf5 loaded!')

    # 视频（流式）——不会占内存
    if not no_video:
        export_episode_streamed(
            dataset_path,
            video_path=os.path.join(dataset_dir, dataset_name + '_video.mp4'),
            mode=mode,
            fps=fps,
            step=step,
            segment_minutes=segment_minutes
        )

    # 曲线
    visualize_joints(
        qpos,
        action,
        plot_path=os.path.join(dataset_dir, dataset_name + '_qpos.png'),
        config=config,
    )
    if is_mobile and base_action is not None:
        visualize_base(
            base_action,
            plot_path=os.path.join(dataset_dir, dataset_name + '_base_action.png'),
        )


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--dataset_dir', type=str, required=True, help='Dataset dir.')
    parser.add_argument('--episode_idx', type=int, required=False, help='Episode index.')
    parser.add_argument('-r', '--robot', required=True,
                        help='Robot config: aloha_solo, aloha_stationary, or aloha_mobile.')
    parser.add_argument('--ismirror', action='store_true', help='Use mirror_episode_* name')

    # 新增选项
    parser.add_argument('--all', action='store_true', help='Export all episodes in dataset_dir')
    parser.add_argument('--no_video', action='store_true', help='Skip exporting video(s)')
    parser.add_argument('--mode', choices=['tiled', 'separate'], default='separate',
                        help='Video export mode: tiled (concat horizontally) or separate files per camera')
    parser.add_argument('--step', type=int, default=1, help='Frame step (1 = export every frame)')
    parser.add_argument('--segment-minutes', type=int, default=None,
                        help='Split output every N minutes (None = no split)')

    main(vars(parser.parse_args()))
