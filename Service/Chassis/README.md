# 麦轮底盘控制模式

## 正常工况（升降为未升起）

`MecanumChassis` 使用车体级 `VxPid_` / `VyPid_` / `WzPid_` 速度环，叠加质量/惯量前馈，
再把车体广义力分配到四个轮子。`ChassisApp` 在低挡（CH9 低、CH10 解锁）给出 vx/vy/wz。

## 底盘升起工况（任意非未升起状态）

`ChassisApp` 检测到 `LiftTestApp::DrivingEnabled()` 为真时，调用
`MecanumChassis::setPerWheelSpeedControl(true)`：

- 不再使用车体 Vx/Vy/Wz 速度环，也不使用车体惯量前馈。
- 由 `vx, vy, wz` 经逆运动学算出四个轮缘目标线速度（m/s）：

  | 轮 | 目标轮缘线速度 |
  | --- | --- |
  | FL | `vx - vy - k*wz` |
  | BL | `vx + vy - k*wz` |
  | BR | `vx - vy + k*wz` |
  | FR | `vx + vy + k*wz` |

  其中 `k = (轴距 + 轮距) / 2`。当前升起时 `ChassisApp` 仍把 `wz` 置零，只保留
  前进/横移目标。
- 每个轮子用自己的 `WheelFLPid_` / `WheelBLPid_` / `WheelBRPid_` / `WheelFRPid_`
  跟踪轮缘线速度；反馈来自对应 M3508 的 `velocity_rad_s` 经方向、减速比和轮径换算。
  PID 输出是轮缘驱动力（N），再乘轮径换成轮力矩，最后乘电机安装方向并除以
  减速比和效率送给 M3508。
- 仍要求至少三个轮子反馈有效才允许输出；少于三个时整拍零力矩。反馈轮集合变化时，
  该轮 PID 会清零，其余轮保持积分。
- 进入/退出每轮模式时清空车体 PID 和四个轮速 PID。`PowerLimit::Apply` 仍在之后执行。
- 四个轮速 PID 的初值目前沿用原车体速度环的量纲和初值：`Kp=50`、`Ki=80`、
  `Kd=0.0001`、积分限幅 `0.02`、输出限幅 `100 N`。它们是待实车整定的初值，可在
  [MecanumChassis.hpp](MecanumChassis.hpp) 中分别修改。

接近轮（升降机构上的 M3508 5/6）的速度环是另一套控制器，参数和使能条件见
[Lift README](../../Application/Lift/README.md)。
