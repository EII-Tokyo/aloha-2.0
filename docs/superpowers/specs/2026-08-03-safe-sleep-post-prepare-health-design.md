# Safe-sleep 准备后健康门设计

## 问题

`recover_robots_to_sleep` 在进入单臂恢复时先开启 `0.30 s` 的运动期
joint-state watchdog，再调用模式切换和扭矩开启服务。实机服务会短暂停止
`xs_sdk` 的 joint-state 发布；正常停顿达到 `0.31–0.59 s` 时，watchdog 会在
机械臂尚未运动前把它误判为失联。后续重试又使用一次性的全臂快照，使刚恢复
反馈的机械臂仍可能被跳过。

## 目标

- 正常的模式切换和扭矩开启停顿不触发运动期 stale 故障。
- 准备完成后必须收到新的、连续有效的 joint-state，才允许任何 HOME/sleep 运动。
- 真正失联、无效位置或准备后反馈未恢复时继续 fail closed。
- 保留运动期间 `0.30 s` watchdog、速度限制、sleep 姿态验证和卸力后稳定性验证。

## 方案

单臂恢复顺序改为：

1. 在运动 watchdog 之外执行有超时上限的 `prepare_robot`。
2. 调用 `health.wait_for_fresh`，要求该臂在准备完成后新增连续三条有效消息；
   使用现有 `moving_timeout` 作为消息最大年龄，使用现有 `gate_timeout` 作为等待上限。
3. 新鲜反馈门通过后才进入 `health.arm_scope`，然后读取当前位置并执行
   HOME → sleep。
4. 运动、姿态验证、关闭扭矩和卸力后稳定性验证继续处于同一个单臂 scope 内。

恢复协调器仍按 leader 优先、follower 其次逐臂处理。开始时的快照只用于快速跳过
当前明确无效的机械臂；每个进入恢复的机械臂都必须通过新增的 post-prepare 门，
因此旧快照不能直接授权运动。

## 失败处理

- `prepare_robot` 超时或异常：该臂标记 `FAILED`，不运动。
- post-prepare 新鲜反馈门超时：该臂标记 `FAILED`，不运动并保留扭矩状态供人工恢复。
- 运动期反馈超过 `0.30 s`：立即中止轨迹，保持现有 fail-closed 行为。
- 一条机械臂失败不阻止协调器检查其他机械臂。

## 测试

- 回归测试模拟准备阶段触发 watchdog fault；修复后准备发生在 scope 外，不应误报。
- 验证 post-prepare 门发生在首次位置读取和首次运动命令之前。
- 验证 post-prepare 门失败时没有运动命令。
- 保留并运行全部 `tests/`，确认原有安全恢复、运动中止和卸力验证行为不回退。

## 实机验收

部署后先停止旧 recorder，重新构建并启动正式环境。确认四臂 joint-state 连续有效、
空间清空后运行正式 safe-sleep；只有四臂均报告 `slept_verified`、sleep 误差合格且
`torque_off_verified=true` 才停止容器并宣布完成。
