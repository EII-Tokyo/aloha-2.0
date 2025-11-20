docker我来详细介绍Docker的常用命令：

## 1. 容器管理命令

### **查看容器**:
```bash
# 查看运行中的容器
docker ps

# 查看所有容器（包括停止的）
docker ps -a

# 查看容器详细信息
docker inspect <container_name>

# 查看容器日志
docker logs <container_name>

# 实时查看日志
docker logs -f <container_name>
```

### **启动/停止容器**:
```bash
# 启动容器
docker start <container_name>

# 停止容器
docker stop <container_name>

# 重启容器
docker restart <container_name>

# 强制停止容器
docker kill <container_name>

# 暂停容器
docker pause <container_name>

# 恢复容器
docker unpause <container_name>
```

### **运行容器**:
```bash
# 运行新容器
docker run <image_name>

# 后台运行
docker run -d <image_name>

# 交互式运行
docker run -it <image_name>

# 指定名称
docker run --name <container_name> <image_name>

# 端口映射
docker run -p 8080:80 <image_name>

# 挂载卷
docker run -v /host/path:/container/path <image_name>

# 设置环境变量
docker run -e KEY=value <image_name>
```

### **删除容器**:
```bash
# 删除停止的容器
docker rm <container_name>

# 强制删除容器
docker rm -f <container_name>

# 删除所有停止的容器
docker container prune

# 删除所有容器
docker rm -f $(docker ps -aq)
```

## 2. 镜像管理命令

### **查看镜像**:
```bash
# 查看本地镜像
docker images

# 查看镜像详细信息
docker inspect <image_name>

# 查看镜像历史
docker history <image_name>
```

### **拉取/推送镜像**:
```bash
# 拉取镜像
docker pull <image_name>

# 推送镜像
docker push <image_name>

# 拉取特定标签
docker pull <image_name>:<tag>
```

### **构建镜像**:
```bash
# 构建镜像
docker build -t <image_name> .

# 指定Dockerfile
docker build -f Dockerfile -t <image_name> .

# 构建时传递参数
docker build --build-arg KEY=value -t <image_name> .
```

### **删除镜像**:
```bash
# 删除镜像
docker rmi <image_name>

# 强制删除镜像
docker rmi -f <image_name>

# 删除悬空镜像
docker image prune

# 删除所有未使用的镜像
docker image prune -a
```

## 3. 网络管理命令

### **查看网络**:
```bash
# 查看网络列表
docker network ls

# 查看网络详细信息
docker network inspect <network_name>

# 查看容器网络
docker network inspect bridge
```

### **创建/删除网络**:
```bash
# 创建网络
docker network create <network_name>

# 创建自定义网络
docker network create --driver bridge <network_name>

# 删除网络
docker network rm <network_name>

# 清理未使用的网络
docker network prune
```

### **连接网络**:
```bash
# 连接容器到网络
docker network connect <network_name> <container_name>

# 断开容器网络
docker network disconnect <network_name> <container_name>
```

## 4. 卷管理命令

### **查看卷**:
```bash
# 查看卷列表
docker volume ls

# 查看卷详细信息
docker volume inspect <volume_name>
```

### **创建/删除卷**:
```bash
# 创建卷
docker volume create <volume_name>

# 删除卷
docker volume rm <volume_name>

# 清理未使用的卷
docker volume prune
```

## 5. 系统管理命令

### **系统信息**:
```bash
# 查看Docker版本
docker version

# 查看系统信息
docker info

# 查看磁盘使用情况
docker system df

# 查看详细磁盘使用
docker system df -v
```

### **清理系统**:
```bash
# 清理所有未使用的资源
docker system prune

# 清理所有资源（包括镜像）
docker system prune -a

# 清理所有资源（包括卷）
docker system prune -a --volumes
```

## 6. 执行命令

### **进入容器**:
```bash
# 进入运行中的容器
docker exec -it <container_name> /bin/bash

# 在容器中执行命令
docker exec <container_name> <command>

# 以root用户进入
docker exec -it --user root <container_name> /bin/bash
```

### **复制文件**:
```bash
# 从容器复制文件到主机
docker cp <container_name>:/path/to/file /host/path

# 从主机复制文件到容器
docker cp /host/path <container_name>:/path/to/file
```

## 7. Docker Compose命令

### **基本操作**:
```bash
# 启动服务
docker compose up

# 后台启动服务
docker compose up -d

# 停止服务
docker compose down

# 重启服务
docker compose restart

# 查看服务状态
docker compose ps

# 查看服务日志
docker compose logs

# 构建服务
docker compose build
```

### **服务管理**:
```bash
# 启动特定服务
docker compose up <service_name>

# 停止特定服务
docker compose stop <service_name>

# 重启特定服务
docker compose restart <service_name>

# 查看特定服务日志
docker compose logs <service_name>
```

## 8. 常用组合命令

### **一键清理**:
```bash
# 停止所有容器并清理
docker stop $(docker ps -q) && docker system prune -f

# 删除所有容器和镜像
docker rm -f $(docker ps -aq) && docker rmi -f $(docker images -q)
```

### **批量操作**:
```bash
# 停止所有运行中的容器
docker stop $(docker ps -q)

# 删除所有停止的容器
docker rm $(docker ps -aq)

# 删除所有悬空镜像
docker rmi $(docker images -f "dangling=true" -q)
```

## 9. 监控和调试

### **资源监控**:
```bash
# 查看容器资源使用
docker stats

# 查看特定容器资源使用
docker stats <container_name>

# 实时监控
docker stats --no-stream
```

### **健康检查**:
```bash
# 查看容器健康状态
docker inspect <container_name> | grep -A 10 "Health"

# 查看健康检查日志
docker inspect <container_name> | grep -A 20 "Health"
```

## 10. 实用脚本

### **清理脚本**:
```bash
#!/bin/bash
# cleanup.sh

echo "Stopping all containers..."
docker stop $(docker ps -q)

echo "Removing all containers..."
docker rm $(docker ps -aq)

echo "Removing all images..."
docker rmi $(docker images -q)

echo "Cleaning up system..."
docker system prune -f

echo "Cleanup completed!"
```

### **备份脚本**:
```bash
#!/bin/bash
# backup.sh

# 备份容器
docker export <container_name> > <container_name>.tar

# 备份镜像
docker save <image_name> > <image_name>.tar
```

## 11. 常用参数说明

### **run命令参数**:
```bash
-d          # 后台运行
-it         # 交互式终端
--name      # 指定容器名称
-p          # 端口映射
-v          # 挂载卷
-e          # 设置环境变量
--network   # 指定网络
--privileged # 特权模式
--rm        # 容器退出后自动删除
```

### **ps命令参数**:
```bash
-a          # 显示所有容器
-q          # 只显示容器ID
-f          # 过滤条件
--format    # 自定义输出格式
```

## 12. 最佳实践

### **命名规范**:
```bash
# 使用描述性名称
docker run --name web-server nginx

# 使用标签
docker run --name app-prod myapp:latest
```

### **资源管理**:
```bash
# 限制内存使用
docker run -m 512m <image_name>

# 限制CPU使用
docker run --cpus="1.5" <image_name>
```

## 总结

**最常用的Docker命令**：

1. **容器管理**: `docker ps`, `docker run`, `docker stop`, `docker rm`
2. **镜像管理**: `docker images`, `docker pull`, `docker build`, `docker rmi`
3. **执行命令**: `docker exec -it <container> /bin/bash`
4. **查看日志**: `docker logs -f <container>`
5. **系统清理**: `docker system prune`
6. **Compose**: `docker compose up`, `docker compose down`

**推荐学习顺序**：
1. 先掌握容器基本操作
2. 然后学习镜像管理
3. 接着学习网络和卷
4. 最后学习Compose和高级功能

这些命令涵盖了Docker的日常使用场景，掌握后可以高效地管理Docker容器和镜像！


# 服务类容器
docker run -d -t --name service_name image_name

# 交互式容器
docker run -it --name interactive_name image_name

# 一次性任务
docker run --rm image_name command

-d: 需要后台运行
-t: 需要终端功能
-i: 需要交互式输入
-it: 需要交互式终端


docker commit a b
docker push