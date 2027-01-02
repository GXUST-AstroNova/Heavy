# 恒速旋转电机（另一结构）

FDCAN2 上新增一台 DM-J4340-2EC：

| 项目 | 值 |
| --- | --- |
| 命令 CAN ID | `0x0f` |
| 反馈 Master ID | `0x25` |
| 所在总线 | FDCAN2（CAN FD + BRS，与升降、航向 DM 同总线） |
| 控制对象 | 另一结构的旋转机构，高挡默认逆时针恒速旋转，CH8 高时为反向卸弹 |

## 行为

- 首次收到有效反馈后清故障、设置软件力矩上限并以零力矩使能。
- 只有 **CH9 高挡且 CH10 解锁** 时电机按设定速度旋转：
  - CH8 低：目标速度为 `+kTargetSpeedRadS`（默认 `1.0 rad/s`），方向为逆时针；
  - CH8 高：目标速度取反为 `-kTargetSpeedRadS`，方向相反，作为卸弹功能。
- CH8 阈值 `kUnloadThreshold = 0.25`，死区 `kUnloadDeadband = 0.02`，高/低切换消抖
  `kUnloadDebounceMs = 20 ms`。CH10 未解锁时无论 CH8 状态如何，目标都为零。
- 低挡、中挡或 CH10 未解锁时，目标速度为零；电机仍使能并用速度环主动保持零速。
- CH9 高挡时底盘和升降保持停止；FDCAN3 的遥控转发不受旋转电机或 CH8 档位影响，
  仍按 RcLink 协议发送全部 16 路通道。
- 反馈失效超过 50 ms 时，本拍输出零力矩并清空速度环；反馈恢复后重新按当前模式控制。
- 当前按“电机输出轴角速度 = 旋转机构角速度”的 1:1 关系处理，没有在软件中叠加额外减速比。
- **CH8 同时是升降的后腿状态输入。** 高挡下升降不动作，但升降状态机仍读取 CH8；
  切回低挡前应先把 CH8 拨回低位，否则回到低挡后会执行 CH8 所对应的升降状态。

## 参数与方向

集中在 [SpinConfig.hpp](SpinConfig.hpp)：

- 默认按 DM 电机正转（逆时针）定义 `kMotorToCounterClockwiseSign = +1`。
  如果实车观察到方向相反，把该符号改为 `-1`。
- 默认目标速度 `kTargetSpeedRadS = 1.0 rad/s`；卸弹时取相反数，速度环反馈仍使用
  逆时针坐标系，再按方向换算成电机力矩。
- 卸弹输入：CH8（0 基下标 7），`kUnloadThreshold = 0.25`、`kUnloadDeadband = 0.02`、
  `kUnloadDebounceMs = 20 ms`。
- 软件速度环：`kSpeedKp = 1.185274655`、`kSpeedKi = 30.62676122`、
  `kSpeedKd = 0.000416046`，积分限幅 `0.2`，输出（力矩）限幅 `6.0 N·m`。
- 目标与反馈均在逆时针坐标系；力矩输出前按方向符号换回电机坐标系。
- 以上为初始值，需要按旋转机构惯量、摩擦和负载实车整定；建议先降低目标速度和力矩上限确认方向。

## 调试器状态

`p g_spin_status`：

- `initialized`、`ready`：电机已注册、已收到反馈并完成使能。
- `feedback_valid`、`motor_status`：当前反馈有效性与 DM 状态码。
- `enabled`：本拍是否满足 CH9 高挡且 CH10 解锁。
- `reverse`：本拍已进入反向卸弹，即 `enabled` 且 CH8 消抖后为高。
- `target_speed_rad_s`、`feedback_speed_rad_s`：逆时针坐标系下的目标与反馈速度。
- `torque_nm`：写入电机的力矩（电机坐标系，已乘方向换算符号）。
