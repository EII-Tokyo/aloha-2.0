# ALOHA Docker 手动操作流程

适用场景：
- 相机启动报错（如 `Device or resource busy`、`Invalid Value`）
- `ros2 launch` 重复启动后状态混乱
- `docker rm -f` 删不掉容器（`did not receive an exit event`）

---

## 0. 启动前检查（每次都做）

```bash
cd ~/aloha-2.0
docker ps -a
```

确认点：
- 不要同时存在多份 ALOHA 硬件容器在运行
- 如果上一轮异常退出，先清理旧容器再启动

---

## 1. 正常启动流程（推荐）

```bash
cd ~/aloha-2.0
docker run --rm -it --memory=48g --network=host -v /dev:/dev -v .:/root/interbotix_ws/src/aloha --privileged lyl472324464/robot:aloha-2.0
```

容器内：

```bash
ros2 launch aloha aloha_bringup.launch.py
```

注意：
- 退出 `ros2 launch` 用 `Ctrl+C`
- 不要用 `Ctrl+Z`（会把任务挂起，容易残留进程）

---

## 2. 相机异常时的手动恢复

常见报错：
- `Failed to set value to sensor`
- `Device or resource busy`
- `depth_module.exposure Invalid Value`

容器内执行：

```bash
pkill -f "ros2 launch aloha aloha_bringup.launch.py"
pkill -f realsense2_camera_node
```

然后确认：

```bash
ros2 node list | grep camera
ros2 topic list | grep image_rect_raw
```

再重新启动：

```bash
ros2 launch aloha aloha_bringup.launch.py
```

---

## 3. 容器删不掉时（核心故障）

典型报错：
- `could not kill container: tried to kill container, but did not receive an exit event`

### 3.1 先尝试普通删除

```bash
docker stop <container_id_or_name>
docker rm -f <container_id_or_name>
```

### 3.2 失败后重启 runtime（需要 sudo）

```bash
sudo systemctl restart containerd
sudo systemctl restart docker
docker ps -a
docker rm -f <container_id_or_name>
```

### 3.3 还失败时（强制）

```bash
sudo pkill -9 -f "containerd-shim.*<container_id>"
sudo systemctl restart docker
docker rm -f <container_id_or_name>
```

### 3.4 最终兜底

```bash
sudo reboot
```

---

## 4. 清理环境（建议定期执行）

```bash
docker container prune -f
docker system prune -f
```

说明：
- 以上命令会清理未使用资源，执行前确认无重要临时容器

---

## 5. 快速健康检查命令

```bash
docker ps -a --format '{{.ID}} {{.Image}} {{.Status}} {{.Names}}'
docker info
```

如果看到以下现象，优先处理 Docker 运行时：
- 大量 `Dead` 容器
- 某容器长期 `Restarting`
- `rm -f` 一直失败且报 exit event 相关错误

---

## 6. 可选：使用自动脚本（已提供）

仓库里有脚本：`scripts/docker_guard.sh`

```bash
./scripts/docker_guard.sh status
./scripts/docker_guard.sh stop
./scripts/docker_guard.sh recover
./scripts/docker_guard.sh start
```

脚本适合日常使用；本文档用于手动兜底排障。

---

## 7. Root 一键恢复脚本（新增）

当出现以下情况时可直接使用：
- 容器删不掉（exit event）
- Docker/runtime 状态脏
- RealSense 运行后系统容易卡死

```bash
cd ~/aloha-2.0
sudo ./scripts/system_recover.sh
```

该脚本会自动执行：
- 重启 `containerd` 和 `docker`
- 关闭 USB autosuspend（`usbcore.autosuspend=-1`，即时）
- 设置 `vm.overcommit_memory=1`（即时）
- 清理已停止容器并打印状态摘要
