# DYNAMIXEL 启动前检查设计

日期：2026-07-29

## 目标

在 ALOHA ROS 节点启动之前，依次检查四条机械臂 DYNAMIXEL 总线。每条总线必须能响应其 motor YAML 中声明的全部电机 ID；否则在任何机械臂驱动、相机或采集程序启动前终止整个 bringup，并输出具体机械臂、关节名称和电机 ID。

本阶段只解决启动前检查，不实现驱动错峰启动、运行期 watchdog、采集期健康门禁或 `load_configs` 默认值修改。

## 安全约束

- 检查只打开串口并发送 Protocol 2.0 `ping`。
- 不写 EEPROM 或 RAM 寄存器。
- 不切换 operating mode、torque 或重启电机。
- 不发送关节、夹爪或底盘运动命令。
- 无论成功、失败还是抛出异常，都关闭当前串口后才检查下一条总线或退出。
- 检查阶段必须发生在四个 `xs_sdk` 节点启动之前，避免同一端口被两个进程同时打开。

## 配置来源

`launch/aloha_bringup.launch.py` 已能从 `config/robot/<robot>.yaml` 获得机械臂名称、型号和方向。启动前检查复用这些信息：

1. 根据机械臂方向读取对应的 `leader_modes_<orientation>.yaml` 或 `follower_modes_<orientation>.yaml`，取得固定设备路径。
2. 根据机械臂型号读取 Interbotix `config/<model>.yaml`。
3. 从 `motors` 映射中读取关节名称和 `ID`，不硬编码 ID 列表。
4. 将同一份解析结果同时用于 ping 与错误报告。

缺少文件、YAML 结构错误、端口不存在、ID 重复或 motor 列表为空，均视为启动前检查失败。

## 组件设计

新增 `aloha/dynamixel_preflight.py`，保持 ROS launch 与硬件访问解耦：

- `MotorExpectation`：机械臂名称、端口、关节名称与 ID 的不可变描述。
- `load_motor_expectations(...)`：解析 robot、mode 和 motor YAML，返回按 robot YAML 顺序排列的四条总线。
- `probe_bus(...)`：打开一个端口，以 1,000,000 bps、Protocol 2.0 依次 ping 预期 ID，并返回缺失电机。
- `run_preflight(...)`：串行执行所有总线；单条总线失败时最多重试三次，每次间隔一秒。
- `DynamixelPreflightError`：携带机械臂、端口、尝试次数、缺失关节/ID 和底层通信错误。

硬件对象通过小型适配器注入，使单元测试可以使用 fake port 和 fake packet handler，不连接真实设备。

`launch/aloha_bringup.launch.py` 在 `launch_setup` 中构造任何 Node/IncludeLaunchDescription 之前调用 `run_preflight`。失败时抛出带完整上下文的 `RuntimeError`，使 launch 返回非零状态；因为此时尚未创建其他动作，所以不会留下部分启动的机械臂或相机节点。

## 重试与错误输出

默认策略：

- 每条总线最多 3 次；
- 两次尝试之间等待 1 秒；
- 一旦一次尝试发现全部电机，立即检查下一条总线；
- 三次后仍缺少任意电机，立即终止，不继续检查后续总线。

示例：

```text
[DYNAMIXEL preflight] follower_left attempt 1/3:
  missing gripper (ID 9) on /dev/ttyDXL_follower_left
[DYNAMIXEL preflight] follower_left attempt 3/3 failed
ALOHA bringup aborted before node startup
```

launch 参数：

- `dynamixel_preflight:=true`，默认启用；
- `dynamixel_preflight_attempts:=3`；
- `dynamixel_preflight_retry_delay:=1.0`。

`dynamixel_preflight:=false` 只用于无硬件的开发或明确的维护场景，不作为生产启动命令。

## 运行依赖

103 当前镜像包含 `/opt/ros/humble/.../dynamixel_sdk`，但缺少其 Python 依赖 `serial`，导入时会报 `ModuleNotFoundError: No module named 'serial'`。

实现时在 Dockerfile 和 ROS 运行依赖中加入 Ubuntu 包 `python3-serial`。不在现有运行容器中临时安装依赖；部署时通过正常镜像构建流程提供。

## 测试

先写失败测试，再实现：

1. 从 leader/follower motor YAML 解析全部关节名称和 ID。
2. 拒绝空 motor 列表、重复 ID、非法 ID 和缺失端口。
3. 四条总线严格串行、顺序与 robot YAML 一致。
4. 第一次成功时不重试。
5. 前两次失败、第三次成功时继续下一条总线。
6. 三次失败时抛出包含机械臂、端口、关节、ID 和尝试次数的异常。
7. 打开失败、ping 异常和普通缺失响应都能关闭端口。
8. launch 在创建任何节点之前执行检查。
9. launch 参数默认值与传递值正确。
10. Dockerfile/package 声明 `python3-serial`。

单元测试不得访问 `/dev/ttyDXL_*`。真实硬件验证另行执行，并需要在机械臂处于安全状态后单独确认。

## 验收标准

- 全部软件单元测试通过。
- 静态测试证明 preflight 位于节点构造之前。
- fake SDK 测试证明失败路径必定关闭端口。
- 103 源码写回后仍不自动启动 Docker、bringup 或机械臂。
- 真实测试时，断开一条已选定的测试链路应得到明确错误并确保没有 ROS 机械臂节点启动；恢复链路后四条总线全部通过才允许继续 bringup。
