# 航向电机（另一结构）

FDCAN2 上新增一台 DM-J4340-2EC：

| 项目 | 值 |
| --- | --- |
| 命令 CAN ID | `0x0e` |
| 反馈 Master ID | `0x24` |
| 所在总线 | FDCAN2（CAN FD + BRS，与升降 DM 同总线） |
| 控制对象 | 另一结构的航向角，顺时针右转为正 |

## 行为

- 首次收到电机反馈时，把当前的航向角记为相对零点；目标角从当前姿态开始，不使用绝对机械零点。
- 只有 **CH9 高挡且 CH10 解锁** 时，右摇杆水平方向（CH1）才改变相对目标：
  - 右打：目标航向顺时针增加；
  - 左打：目标航向顺时针减小；
  - 摇杆回中、退出高挡、CH10 未解锁或遥控无效时，目标角保持，松杆后不会回零。
- 控制输出是软件 PD + 目标速度前馈，只发送力矩；DM 的 MIT `kp/kd` 不参与控制。
- 首次有效反馈后清故障并调用 `enable()`；此后只要反馈有效就保持当前目标。**在低挡、中挡以及 CH10 未解锁时电机也保持目标**，但不会响应右摇杆。若希望非高挡时完全失能，请告知。
- 任一时刻反馈失效超过 50 ms 时，本拍输出零力矩并保留目标；反馈恢复后继续回目标角。
- `ch9` 高挡时底盘和升降仍然停止；FDCAN3 的遥控转发不受影响，仍按 RcLink 协议发送。
- 当前没有目标角软件限位。
- 目前按“电机输出轴角 = 结构航向角”的 1:1 关系处理；如果中间还有减速器或同步带，需要另加传动比换算。

## 参数与方向

集中在 [HeadingConfig.hpp](HeadingConfig.hpp)：

- 航向坐标：顺时针右转为正；默认按 DM 电机正转（逆时针）安装处理，所以
  `kMotorToClockwiseSign = -1`。如果实车右打反而左转，把这个符号取反。
- 右摇杆右打为正，`kStickToClockwiseSign = +1`。
- 最大目标速度 `kMaxSpeedRadS = 1.0 rad/s`。
- PD：`kPositionKp = 150 N·m/rad`，`kVelocityKd = 3 N·m·s/rad`。
- 软件力矩上限 `kMaxTorqueNm = 8 N·m`。
- 无位置积分；这些是初始值，需要按另一结构的惯量、摩擦和负载实车整定。

## 调试器状态

`p g_heading_status`：

- `ready`：已经拿到反馈、设置相对目标并使能。
- `feedback_valid`、`motor_status`：当前反馈有效性与 DM 状态码。
- `jog_enabled`：本拍 CH9 高挡且 CH10 解锁。
- `stick`：右摇杆水平归一化值。
- `target_heading_rad`、`feedback_heading_rad`：顺时针坐标系下的相对目标与反馈。
- `target_speed_rad_s`、`feedback_speed_rad_s`：目标速度前馈与反馈速度。
- `torque_nm`：写入电机的力矩（电机坐标系，已乘方向换算符号）。
