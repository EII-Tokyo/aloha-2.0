# Instructions

This codebase is copied from the [Interbotix ALOHA repo 2.0 branch](https://github.com/Interbotix/aloha/tree/2.0), and contains teleoperation and dataset collection and evaluation tools for the Stationary ALOHA kits.

# Quick Start

## Copy the codebase

```bash
cd ~/
git clone https://github.com/EII-Tokyo/aloha-2.0
```

## Hardware Guide

## Software Guide

The arm and cameras need to be bound to a unique device. The following sections will provide steps on setting up unique symbolic links for each device.

### Arm Symlink Setup
We will configure udev rules for the arms such that they are bound to the following device names:
- ttyDXL_leader_left
- ttyDXL_leader_right
- ttyDXL_follower_left
- ttyDXL_follower_right

To set these up, do the following:

1. Plug in only the leader left robot to the computer.

2. Determine its device name by checking the `/dev` directory before and after plugging the device in. This is likely something like `/dev/ttyUSB0`.

3. Print out the device serial number by running the following command:
```bash
udevadm info --name=/dev/ttyUSB0 --attribute-walk | grep ATTRS{serial} | head -n 1 | cut -d '"' -f2
```

4. The output of the command will look like `FT88YWBJ` and be the serial number of the arm’s U2D2 serial converter.

5. Add the following line to the computer’s fixed Interbotix udev rules at `/etc/udev/rules.d/99-fixed-interbotix-udev.rules`:

```bash
SUBSYSTEM=="tty", ATTRS{serial}=="<SERIAL NUMBER>", ENV{ID_MM_DEVICE_IGNORE}="1", ATTR{device/latency_timer}="1", SYMLINK+="ttyDXL_leader_left"
#                                 ^^^^^^^^^^^^^^^ The result from the previous step
```

6. Repeat for the rest of the arms.

7. To update and refresh the rules, run the following command:

```bash
sudo udevadm control --reload && sudo udevadm trigger
```

8. Plug all arms back into the computer and verify that you can see all devices:

```bash
ls -l /dev/ttyDXL*
```

### Camera Setup

1. Open realsense-viewer

```bash
realsense-viewer
```

**Note**

If realsense-viewer is not already installed on your machine, follow these steps on the [librealsense GitHub repository](https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md) to install librealsense2-utils.

2. Plug in a single camera and check the sidebar for its entry. If it does not show up in the side bar, click Add Source and find the Intel RealSense D405 in the drop down.

3. Click on Info for the camera, find the Serial Number, and copy it.
![Serial Number of Camera](./images/rsviewer_serialno2.png)

4. Put the camera serial number in the appropriate config entry at `~/aloha-2.0/config/robot/aloha_stationary.yaml`.

5. Repeat for the rest of the cameras. If the workspace has not been symbolically-linked, a rebuild may be necessary.

## Operation Commands

- Start docker and bring up the robot
```bash
docker run --rm -it --memory=48g --network=host -v /dev:/dev -v .:/root/interbotix_ws/src/aloha --privileged lyl472324464/robot:aloha-2.0
ros2 launch aloha aloha_bringup.launch.py robot:=aloha_stationary # launch hardware drivers and control software
```

- Shut down
```bash
docker ps # get the container id
docker exec -it <container_id> /bin/bash # enter the container
export INTERBOTIX_ALOHA_IS_MOBILE=false # true for Mobile, false for Stationary
cd /root/interbotix_ws/src/aloha/scripts/
python3 sleep.py -r aloha_stationary -a
```

- Teleop
```bash
docker ps # get the container id
docker exec -it <container_id> /bin/bash # enter the container
cd /root/interbotix_ws/src/aloha/scripts/
python3 teleop.py -r aloha_stationary -t
```

- Record episodes
```bash
docker ps # get the container id
docker exec -it <container_id> /bin/bash # enter the container
cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes.py \
      --task_name aloha_stationary \
      --robot aloha_stationary


cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py \
      --task_name aloha_stationary \
      --robot aloha_stationary

```

`record_episodes_copy.py` 默认流程：
- 启动后双臂移动到固定初始臂位姿，夹爪随机张合。
- 闭合两侧 leader 夹爪后，follower 开始跟随，同时立即开始采集数据。
- 采集中按 `b` 结束采集，并由 leader 带 follower 回到初始位置。
- 回到初始位置时，夹爪先张开，再移动到随机张合状态。
- 默认会把“回到初始位置”这段过程数据也保存进数据集。
- 默认启用第 4/6 关节连续角度处理：leader 侧会展开 `forearm_roll` 和
  `wrist_rotate` 的跨圈角度，follower 侧会把这两个关节切到 Dynamixel
  `ext_position` 模式，用于避免超过一圈后的位置跳变/失控。
- 如需关闭第 4/6 关节连续角度处理，运行时加 `--no-continuous-roll-joints`。
- HDF5 会在属性中记录 `continuous_roll_joints` 以及连续关节名称，便于追踪数据来源。

常用可复制命令：
```bash
# 1. 默认采集：
#    启动后双臂移动到固定初始臂位姿，夹爪随机张合。
#    闭合两侧 leader 夹爪后，follower 开始跟随并立即开始采集。
#    采集中按 b 结束采集；leader 带 follower 回到初始位置。
#    回到初始位置时夹爪先张开，再移动到随机张合状态。
#    回程过程默认会保存进数据集。
cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py --task_name aloha_stationary --robot aloha_stationary

# 2. 随机初始臂位姿采集：
#    启动后双臂移动到采样的随机初始臂位姿，夹爪随机张合。
#    闭合两侧 leader 夹爪后，follower 开始跟随并立即开始采集。
#    采集中按 b 结束采集；leader 带 follower 回到默认初始臂位姿。
#    回到初始位置时夹爪先张开，再移动到随机张合状态。
#    回程过程默认会保存进数据集。
cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py --task_name aloha_stationary --robot aloha_stationary --random-start-positions

# 3. 按 b 开始采集：
#    启动后双臂移动到固定初始臂位姿，夹爪随机张合。
#    闭合两侧 leader 夹爪后，follower 开始跟随，但此时不写入数据。
#    调整 leader 到想要的采集起点后，第一次按 b 开始采集。
#    第二次按 b 结束采集；leader 带 follower 回到初始位置。
#    回到初始位置时夹爪先张开，再移动到随机张合状态。
#    回程过程默认会保存进数据集。
cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py --task_name aloha_stationary --robot aloha_stationary --start-trigger b

# 4. 不保存回程过程：
#    启动后双臂移动到固定初始臂位姿，夹爪随机张合。
#    闭合两侧 leader 夹爪后，follower 开始跟随并立即开始采集。
#    采集中按 b 结束采集；leader 仍然会带 follower 回到初始位置。
#    回到初始位置时夹爪先张开，再移动到随机张合状态。
#    只保存正式操作段，不保存回到初始位置的过程数据。
cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py --task_name aloha_stationary --robot aloha_stationary --no-save-return-to-start-on-b

# 5. 组合用法：随机初始臂位姿 + 按 b 开始采集 + 不保存回程过程：
#    启动后双臂移动到采样的随机初始臂位姿，夹爪随机张合。
#    闭合两侧 leader 夹爪后，follower 开始跟随，但此时不写入数据。
#    调整 leader 到想要的采集起点后，第一次按 b 开始采集。
#    第二次按 b 结束采集；leader 带 follower 回到默认初始臂位姿。
#    回到初始位置时夹爪先张开，再移动到随机张合状态。
#    只保存正式操作段，不保存回到初始位置的过程数据。
cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py --task_name aloha_stationary --robot aloha_stationary --random-start-positions --start-trigger b --no-save-return-to-start-on-b


cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py --task_name aloha_stationary --robot aloha_stationary --start-trigger b
```
codex: ```bash
codex --sandbox danger-full-access --ask-for-approval never
参数说明：
- `--random-start-positions`：使用 `config/sampled_start_positions_1000_structured.json` 中采样的随机初始臂位姿。不加该参数时使用固定初始臂位姿。
- `--start-trigger gripper`：默认值。闭合两侧 leader 夹爪后立即开始采集。
- `--start-trigger b`：闭合两侧 leader 夹爪后 follower 先跟随，但不写入数据；第一次按 `b` 开始采集，第二次按 `b` 结束采集。
- `--no-save-return-to-start-on-b`：按 `b` 结束后仍然回到初始位置，但不保存回程过程，只保存正式操作段。
- `--continuous-roll-joints`：启用第 4/6 关节连续角度处理。当前为默认开启，一般无需手动添加。
- `--no-continuous-roll-joints`：关闭第 4/6 关节连续角度处理，回到普通 position 模式。
- `--episode_idx <N>`：指定保存的 episode 编号；不加时自动选择下一个可用编号。
- `-b` 或 `--enable_base_torque`：移动底盘场景使用，开启 base torque。
- `-g` 或 `--gravity_compensation`：启动时开启 leader 重力补偿。

## 101 USB 脚踏板远程控制 103

脚踏板后台中继只发送 `b`，不负责启动 ROS、Docker、机器人或采集程序。
它通过 101→103 的现有 SSH 连接进入 `aloha2-collect`，再使用容器内权限为
`0600` 的 Unix socket 通知采集脚本，不开放新的网络端口。

### 首次安装（在 103 上操作）

先把当前 `hxz` 仓库中的安装包复制到 101 的临时目录，再预览安装动作：

```bash
cd /home/eii/aloha-2.0
tar --exclude=.git -czf /tmp/aloha-foot-pedal-hxz.tar.gz \
  aloha/__init__.py \
  aloha/foot_pedal_relay.py \
  scripts/foot_pedal_relay.py \
  scripts/install_foot_pedal_relay.sh \
  deploy/foot_pedal
scp /tmp/aloha-foot-pedal-hxz.tar.gz eii@192.168.1.101:/tmp/
ssh eii@192.168.1.101 \
  'rm -rf /tmp/aloha-foot-pedal-hxz && mkdir /tmp/aloha-foot-pedal-hxz && \
   tar -xzf /tmp/aloha-foot-pedal-hxz.tar.gz -C /tmp/aloha-foot-pedal-hxz && \
   /tmp/aloha-foot-pedal-hxz/scripts/install_foot_pedal_relay.sh --dry-run'
```

确认预览只包含 `/opt/aloha-foot-pedal`、udev 规则、systemd unit 和
`/etc/aloha-foot-pedal.env` 后应用：

```bash
ssh eii@192.168.1.101 \
  'sudo -n /tmp/aloha-foot-pedal-hxz/scripts/install_foot_pedal_relay.sh --apply'
```

安装完成时服务仍是 disabled，不会接收或转发任何脚踏事件。

### 配置脚踏板并启用服务

101 上有两个型号相同的 Logitech 接收器。当前脚踏板已经实机确认从稳定路径
`pci-0000:00:14.0-usb-0:8:1.1-event-mouse` 上报 `EV_KEY` 的
`BTN_LEFT`（数值 272），桌面环境才会把它映射为字符 `b`。后台服务必须监听
原始设备路径和原始事件码，不依赖当前焦点窗口：

```bash
ssh eii@192.168.1.101 \
  'printf "%s\n" \
   "PEDAL_DEVICE=/dev/input/by-path/pci-0000:00:14.0-usb-0:8:1.1-event-mouse" \
   "PEDAL_EVENT_CODE=272" | \
   sudo -n tee /etc/aloha-foot-pedal.env >/dev/null && \
   sudo -n chmod 0600 /etc/aloha-foot-pedal.env'

ssh eii@192.168.1.101 \
  'sudo -n systemctl enable --now aloha-foot-pedal.service && \
   systemctl --no-pager --full status aloha-foot-pedal.service'
```

### 采集

在 103 的 `aloha2-collect` 容器中启动：

```bash
cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b
```

看到 `[remote-trigger] 监听 Unix socket` 后：

1. 第一次踩踏：输出 `[b] 开始采集 episode 数据`。
2. 第二次踩踏：输出回到初始位置并保存数据的信息。

脚踏板松开、按住产生的 repeat，以及 400 ms 内的机械抖动不会再次触发。
SSH、容器或 socket 不可用时，当前按压会被丢弃，恢复后不会补发旧按压。

### 状态、日志和恢复

```bash
# 101：服务与日志
ssh eii@192.168.1.101 \
  'systemctl is-active aloha-foot-pedal.service; \
   journalctl -u aloha-foot-pedal.service -n 50 --no-pager'

# 103：确认采集进程和 socket
docker exec aloha2-collect pgrep -af record_episodes_copy.py
docker exec aloha2-collect stat -c '%a %U %G %n' /tmp/aloha-record-trigger.sock

# 暂停脚踏板中继（不会停止采集程序）
ssh eii@192.168.1.101 \
  'sudo -n systemctl disable --now aloha-foot-pedal.service'
```

如果更换 USB 接口或接收器，先停止服务，重新监听原始 evdev 事件，确认新的
稳定设备路径和事件码后再修改配置并启用。不要把普通键盘设备填入配置，否则
普通键盘输入可能触发采集。


- Visualize episodes  #
```bash
docker ps # get the container id
docker exec -it <container_id> /bin/bash # enter the container
cd /root/interbotix_ws/src/aloha/scripts/
python3 visualize_episodes.py --dataset_dir ../aloha_data/aloha_stationary/ --episode_idx 0 -r aloha_stationary
```
python3 visualize_episodes_new.py \
  --dataset_dir ../aloha_data/aloha_stationary/ \
  --episode_idx 0 -r aloha_stationary \
  --mode tiled --segment-minutes 10


- Replay episodes
```bash
docker ps # get the container id
docker exec -it <container_id> /bin/bash # enter the container
cd /root/interbotix_ws/src/aloha/scripts/
python3 replay_episodes.py --dataset_dir ../aloha_data/aloha_stationary/ --episode_idx 83 -r aloha_stationary
```

# Structure
- [``aloha``](./aloha/): Python package providing useful classes and constants for teleoperation and dataset collection.
- [``config``](./config/): a config for each robot, designating the port they should bind to, more details in quick start guide.
- [``launch``](./launch): a ROS 2 launch file for all cameras and manipulators.
- [``scripts``](./scripts/): Python scripts for teleop and data collection




83.删除：rm ../aloha_data/aloha_stationary/4.round_bottom/episode_0.hdf5


24  python3 record_episodes_copy.py --task_name aloha_stationary --robot aloha_stationary
   25  python3 replay_episodes.py --dataset_dir ../aloha_data/aloha_stationary/7.large_full/ --episode_idx 0 -r aloha_stationary
   26  python3 visualize_episodes_new.py   --dataset_dir ../aloha_data/aloha_stationary/7.large_full/   --episode_idx 0 -r aloha_stationary   --mode tiled --segment-minutes 10


   for i in {0,1,2..47}; do
  python3 visualize_episodes.py \
    --dataset_dir ../aloha_data/aloha_stationary/2015.11.26_twist_two/ \
    --episode_idx $i \
    -r aloha_stationary
done

for i in {9,10,22..40}; do
  python3 visualize_episodes.py \
    --dataset_dir ../aloha_data/aloha_stationary/1.twist_one+looking/ \
    --episode_idx $i \
    -r aloha_stationary
done
python3 replay_episodes.py --dataset_dir ../aloha_data/aloha_stationary/1.twist_one+looking/ --episode_idx $i -r aloha_stationary
