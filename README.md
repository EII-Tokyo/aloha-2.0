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

## 103 本机 USB 脚踏板控制采集

脚踏板实际连接在 103，并已识别为 `3553:b001 PCsensor FootSwitch`。采集容器
直接读取稳定设备路径
`/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd`；一次踩踏上报
`EV_KEY / KEY_B(48)` 的按下和松开事件。

不需要 101、SSH 中继、额外 systemd 服务或当前 Terminal 焦点。此前的
101→103 中继设计已废弃，101 上的 `aloha-foot-pedal.service` 应保持
`disabled/inactive`。

### 采集

在 103 的 `aloha2-collect` 容器中启动：

```bash
cd /root/interbotix_ws/src/aloha/scripts/
python3 record_episodes_copy.py \
  --task_name aloha_stationary \
  --robot aloha_stationary \
  --start-trigger b
```

看到以下两条信息后，脚踏板已经就绪：

```text
[remote-trigger] 监听 Unix socket：/tmp/aloha-record-trigger.sock
[foot-pedal] 监听设备：/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd
```

1. 第一次踩踏：输出 `[b] 开始采集 episode 数据`。
2. 第二次踩踏：回到初始位置、验证并原子发布当前 episode。
3. 发布成功后程序不会退出，也不会重新创建机器人节点；它会选择下一个未占用
   的 episode 编号并等待下一次 `b`。
4. 再踩一次开始下一条 episode，再踩一次结束并发布。可在同一个采集进程中
   重复此流程。

只接受按下事件；松开、repeat、其他按键和其他输入设备不会触发。终端手动输入
`b` 和私有 Unix socket 触发仍然可用，并与脚踏板共享同一个加锁的状态控制器。
回位、写盘、验证和原子发布期间多余的踩踏会被忽略，不会意外开始下一条数据。

每条数据先写入当前数据集目录内由本进程独占的 staging 目录。只有 HDF5 必需
数据集、时间步数量和全部相机 MP4 都可读时，staging 才会原子发布成
`episode_N/`。验证失败、发布冲突或异常不会递增编号，也不会暴露半成品目录。
首条显式 `--episode_idx` 可沿用确认覆盖语义；后续 episode 永不自动覆盖已有
目录、旧式 `episode_N.hdf5` 或其他进程持有的编号。

采集终端的停止热键：

- `d`：仅在正在采集时生效；丢弃当前 attempt，回到本轮选定的同一起点，不
  sleep、不退出，也不占用新的 episode 编号。使用 `--start-trigger b` 时，
  回位完成后等待下一次 `b`；使用默认的 `--start-trigger gripper` 时，回位
  完成后自动开始全新的 attempt。
- `s`：丢弃尚未发布的当前 episode，自动回到 sleep 位并退出。
- `m`：验证并发布当前 episode，自动回到 sleep 位并退出。
- `r`：验证并发布当前 episode，明确跳过 sleep 后退出。
- `Ctrl+C`：第一次请求与 `s` 相同的安全停止；如果主线程被 ROS 或机器人调用
  阻塞，第二次 `Ctrl+C` 会升级中断并进入同一个 sleep 清理流程。

若采集达到配置的最大时间步数而没有收到第二次 `b`，程序会验证并发布当前
episode，然后回到 sleep 位并退出，不会自动进入下一条。

`d` 必须在运行 `record_episodes_copy.py` 的终端中输入，因此该终端需要获得
键盘焦点；脚踏板只产生 `b`，不会产生 `d`。在 `d` 回位期间，
`b`、`d`、`m`、`r` 会被忽略。回位成功后，丢弃 attempt 的内存数据、视频
候选数据和临时诊断日志都不会进入最终 episode。

电机 6 JSONL 诊断默认关闭，避免诊断服务请求影响实时采集和回位。仅在专门排查
电机问题时显式增加：

```bash
--motor6-diagnostics --motor6-diagnostics-rate-hz 0.5
```

诊断会按机器人型号选择寄存器；leader 不读取不支持的 current 寄存器。如果
回位前的 operating-mode 或 torque 服务在 2 秒内没有返回，程序会放弃本次
attempt 并进入 no-save 安全清理，不会无限等待或错误地宣告 retry 已就绪。
最终 `sleep.py` 子进程也有 30 秒总时限；超时会明确报告机器人可能未完全到达
sleep 位，而不会让采集主进程永久挂住。

键盘监听线程在第二次 `b` 后仍会保持工作，直到整个采集程序退出。因此在回到
初始位置或准备保存期间，仍可按 `s` 请求“不保存并安全 sleep”。在
discard 回位或最终保存回位期间，第一次 `s` 会立即取消保存，但不会中断正在
执行的回位动作；程序会等待非 daemon 回位线程完成并 join，然后进入 sleep
清理。后续 `m`、`r` 或重复 `s` 不会改变这次安全停止。真正进入 sleep 清理
后，`s` 会被忽略，避免中断机器人回位。部署后的常驻监听仅对下一次启动的
采集进程生效，不会热更新正在运行的旧进程。

正常停止优先使用 `s`。不要使用 `Ctrl+\` 或 `kill -9`；它们可能绕过机器人
清理。只有在安全停止机制本身失效时，才按故障恢复流程从外部终止进程并单独
执行 `sleep.py`。

### 状态、日志和恢复

```bash
# 103：确认脚踏板、采集进程和 socket
ls -l /dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd
docker exec aloha2-collect pgrep -af record_episodes_copy.py
docker exec aloha2-collect stat -c '%a %U %G %n' /tmp/aloha-record-trigger.sock

# 101：确认旧中继保持禁用
ssh eii@192.168.1.101 \
  'systemctl is-enabled aloha-foot-pedal.service; \
   systemctl is-active aloha-foot-pedal.service'
```

设备暂时不存在或断开时，采集程序会打印警告并按稳定路径重试；终端和 socket
触发仍可使用。部署代码后只需重启 `record_episodes_copy.py`，不需要重启
103、ROS、机器人或 `aloha2-collect` 容器。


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
