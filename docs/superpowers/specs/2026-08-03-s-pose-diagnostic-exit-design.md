# `s` 退出时将姿态误差降级为诊断信息

## 背景

当前 recorder 收到 `s` 后会丢弃未完成 episode，并交给独立
`sleep.py` 完成四臂归位。只要任一机械臂最终姿态误差超过
`0.10 rad`，整个流程就保持 `UNSAFE_HOLD`。实际使用中，错误姿态
本身是需要保留的诊断证据，操作者也能直接观察机械臂，因此 `s`
不应仅因姿态超差而拒绝退出。

## 范围

只放宽键盘 `s` 发起的无保存退出：

- `s`：姿态误差只记录，不再阻止扭矩关闭和退出。
- `m`、`r`：保持严格姿态验证。
- `Ctrl+C`、SIGTERM 和故障退出：保持严格姿态验证。
- 反馈缺失、运动故障、扭矩关闭失败或扭矩关闭后不稳定：仍然
  fail-closed，进入 `UNSAFE_HOLD`。

## 设计

`SafeStopController` 保存一次退出请求的明确策略。只有
`request_from_s()` 接受首次 `s` 时设置 `allow_pose_deviation=True`；
其他保存、停止、故障和信号入口都保持或恢复为 `False`。
finalizer 在开始独立恢复时读取冻结后的策略，并将其显式传递给
`supervise_external_recovery()`、`run_external_recovery()` 和新鲜
`sleep.py` child。child 使用专用命令行参数接收该策略，不能根据
错误文本或阈值大小推断。

`safe_sleep._sleep_one_robot()` 仍执行原来的目标规划、运动和三次
姿态采样。当姿态验证失败时：

- 严格模式：保持现有 `failed / verify_sleep_pose` 结果。
- `s` 宽松模式：保留 `max_error_rad`，生成明确的姿态偏差诊断，
  然后继续执行扭矩关闭与关闭后稳定性验证。

只有扭矩关闭及其稳定性验证通过后，该机械臂才返回
`slept_verified`。结果 reason 必须明确说明姿态偏差被 `s` 策略接受，
以免把错误姿态误报为正常姿态。该 reason 和 `max_error_rad` 继续写入
safety JSON，并显示在 recorder 终端。

## 状态与输出

姿态超差但扭矩关闭成功时，终端应包含类似：

```text
[safe-sleep] leader_right pose deviation accepted for s exit:
0.173 rad > 0.100 rad; torque-off verified
```

最终允许进入 `SAFE_TO_STOP`，同时 safety JSON 中保留该机械臂的
`max_error_rad` 和诊断 reason。状态不再声称姿态正确，只证明本次
`s` 退出允许姿态偏差且扭矩已关闭。

## 测试

- 同一姿态超差在宽松模式继续完成扭矩关闭并可安全退出。
- 同一姿态超差在严格模式仍返回 `failed`。
- 宽松模式下扭矩关闭或关闭后稳定性失败仍不可退出。
- 只有首次键盘 `s` 设置策略；`m`、`r`、Ctrl+C 和故障入口不设置。
- recorder 只在 `s` outcome 中把 child 参数传为宽松模式。
