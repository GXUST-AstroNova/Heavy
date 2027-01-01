# 底盘 yaw 惯量测试任务

这个测试任务用于采集 1 kHz 的开环 yaw 力矩响应数据，供 `kYawInertiaKgM2` 的离线辨识使用。
它不是正常的底盘速度环：测试运行期间会接管四路电机，绕过速度环和 45W 功率限制。

## 运行前

- 把底盘架起或放到低摩擦 yaw 转台上，保证能绕 yaw 自由转动。
- 上电前确认 CH7 为低，并保持车体静止；CH10 解锁不作为测试条件。
- 测试开关是 **CH7（0 基下标 6）**。上电后必须先观察到 CH7 低，再把它拉高才会触发，避免上电即启动。
- 数据只保存到 RAM，复位或掉电会丢失；不写 Flash。

## 触发与测试流程

- CH7 上升沿启动一次自动测试；测试启动后 CH7 再拉低不会中止。
- 测试序列：

| 区间 | 时长 | yaw 力矩 |
| --- | --- | --- |
| 预滚 | 500 ms | 0 |
| 每对脉冲 | +6 N·m 持续 60 ms，0 持续 300 ms，−6 N·m 持续 60 ms，0 持续 300 ms |  |
| 脉冲对数 | 3 对 |  |
| 后滚 | 500 ms | 0 |

总时长约 3160 ms；1 kHz 采样，完整测试约 3161 个样本。采样在 TIM7 的 1 kHz Tick 中进行，记录四路电机实际力矩和 gyro z。

- 测试完成或中止后：
  - 若 CH7 仍为高，保持零力矩并冻结常规底盘控制，直到 CH7 回低；
  - 若 CH7 已为低，恢复常规控制；
  - 恢复前重置 `MecanumChassis` 的 PID 和目标。
- 中止条件：RC 失效、IMU 离线、任一电机反馈失效、日志缓冲满。中止时立即输出零力矩，并把原因写入日志头。
- 每次重新触发都会覆盖上一个测试的日志头和样本。请在再次触发前读取数据。

## 日志位置和布局

- 符号：`g_yaw_test_log`（C 链接）。
- 段：`.test_log`，放在 `RAM_D1`；当前 ELF 中起始地址为 `0x24000000`，按 ELF 符号/段地址为准。
- 头大小 64 B；每个样本 24 B；容量 10 000 个样本；整段大小 240 064 B。
- 日志未被清零，读取时以 `header.sample_count` 为有效样本数，只读 `header + 64 B + sample_count * 24 B`。
- 当前工程只开 I-Cache，没有 D-Cache，CPU 写入后可直接被调试器看到；写入结束前有 `__DSB()`。

### 头部（64 B）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | u32 | magic | `0x59415754` |
| 4 | u32 | version | `1` |
| 8 | u32 | state | 0 Idle / 1 Running / 2 Done / 3 Aborted |
| 12 | u32 | sample_count | 有效样本数 |
| 16 | u32 | capacity | 10000 |
| 20 | u32 | sample_rate_hz | 1000 |
| 24 | u32 | pre_ms | 500 |
| 28 | u32 | pulse_ms | 60 |
| 32 | u32 | gap_ms | 300 |
| 36 | u32 | pulse_pairs | 3 |
| 40 | float | pulse_torque_nm | 6.0 |
| 44 | u32 | start_tick_ms | 测试启动时的 HAL tick |
| 48 | u32 | abort_reason | 0 None / 1 RcInvalid / 2 ImuInvalid / 3 MotorInvalid / 4 BufferFull |
| 52..63 | u32[3] | reserved | 0 |

### 样本（24 B，从偏移 64 开始）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | u32 | time_ms | 采样时间；保证严格递增 |
| 4 | float | motor_torque_nm[0] | FL 电机轴实际力矩 |
| 8 | float | motor_torque_nm[1] | BL 电机轴实际力矩 |
| 12 | float | motor_torque_nm[2] | BR 电机轴实际力矩 |
| 16 | float | motor_torque_nm[3] | FR 电机轴实际力矩 |
| 20 | float | gyro_z_rad_s | BMI088 原始 gyro z，车体 +z 为正，未减零偏 |

`time_ms` 来自 `HAL_GetTick()`；若 1 kHz 定时器抖动导致同一 HAL tick 内出现两个样本，第二个样本的时间会顺延 1 ms，保证时间严格递增。

## 用调试器读取

用当前 ELF 的符号读取 `g_yaw_test_log`。例如用 GDB：

```gdb
symbol-file build/Debug/Heavy.elf
target extended-remote :3333        # 按你的 DAP/OpenOCD 配置修改
p g_yaw_test_log.header
set $n = g_yaw_test_log.header.sample_count
dump binary memory yaw_log.bin &g_yaw_test_log ((char*)&g_yaw_test_log + 64 + $n * 24)
```

也可以按 `.test_log` 段地址读取；当前链接布局下为 `0x24000000`，但请以 `arm-none-eabi-nm build/Debug/Heavy.elf | grep g_yaw_test_log` 的结果为准。等待 `header.state` 变成 Done（2）或 Aborted（3）后再读。

## 换算和分析

当前电机方向为 `{-1,-1,1,1}`（轮序 FL、BL、BR、FR），日志中四路电机力矩按 FL、BL、BR、FR 保存。车体 yaw 力矩为：

```text
k = (0.351 + 0.465) / 2 = 0.408 m
r = 0.075 m
gear = 268 / 17
eff = 0.95

Mz = (k / r) * gear * eff * (t_FL + t_BL + t_BR + t_FR)
```

其中 `t_i` 是日志中的 `motor_torque_nm`（电机轴实际力矩）。取前 500 ms 预滚段的 gyro z 均值作为零偏并从后续 `gyro_z_rad_s` 中扣除，然后转成供 [j_identify.py](../Tools/chassis_id/j_identify.py) 使用的 CSV：

```csv
time_s,torque_nm,omega_rad_s
```

`time_s` 可由 `time_ms` 转换得到；如果保留 ms，也可用 `--time-unit ms`。脚本会逐脉冲计算 `J = ∫Mz dt / Δω` 并输出中位数。测试时的 yaw 力矩命令绕过了 45W 功率限制，但电机内部电流环仍然工作，所以日志记录的是实际力矩，而不是指令值。

## 注意

- 这样得到的是“装车旋转组件的等效惯量”，包含轮子/传动系影响；严格刚体 `Izz` 需用双线摆或 CAD。
- 测试期间不要触碰车体；在 CH7 触发前让车静止，预滚段可作为静止/零偏检查。
- 如果日志头一直是 Idle，先确认 CH7 已低，再重新从低拉高；同时确认 IMU 在线、四路电机反馈有效。
- 目前没有串口自动输出；数据通过调试器从 RAM 读取。若需要掉电保存，再考虑使用 W25Q64 或内部 Flash。
