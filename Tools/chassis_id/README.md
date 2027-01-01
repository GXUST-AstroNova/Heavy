# 底盘 yaw 转动惯量离线辨识

`j_identify.py` 用**短脉冲法**从 CSV 数据估计底盘的偏航转动惯量 `kYawInertiaKgM2`：

```text
J = ∫(torque - baseline) dt / Δω
```

脚本只使用 Python 标准库，不依赖 numpy/scipy，也不需要 MATLAB；只需要一个 CSV 文件。
本次只做离线分析，不负责驱动电机、采集数据或连接 DAP/VOFA。

## 输入 CSV

必须带表头，默认列名如下（可用命令行参数改成别的列名或 0 基下标）：

| 列名 | 单位 | 含义 |
| --- | --- | --- |
| `time_s` | s | 采样时刻，必须严格递增 |
| `torque_nm` | N·m | 实际施加的 yaw 力矩，+z（逆时针）为正 |
| `omega_rad_s` | rad/s | 底盘绕 z 轴的角速度，+z（逆时针）为正 |

示例：

```csv
time_s,torque_nm,omega_rad_s
0.000,0.100,0.000
0.002,0.100,0.000
...
```

`torque_nm` 建议由**实际电机电流反馈**折算，不要只用指令值，因为 45W 功率限制会缩放电流。
若需要从电流计算：单轮轮端力矩约

```text
tau_wheel ≈ I_motor[A] * 0.0156 N·m/A * (268/17) * 0.95
Mz = 4 * k * tau_wheel / r,  k = (0.351 + 0.465) / 2 m,  r = 0.075 m
```

（符号按实际电机安装方向取；这条公式只适用于四轮等幅纯 yaw 力矩。）

## 用法

```bash
# 合成数据自检（不需要 CSV）
python Tools/chassis_id/j_identify.py --selftest

# 默认列名，时间单位 s
python Tools/chassis_id/j_identify.py log.csv

# 你的 CSV 时间是 ms，或列名不同：用参数指定
python Tools/chassis_id/j_identify.py log.csv --time-unit ms --time-col time_ms \
    --torque-col torque_nm --omega-col omega_rad_s

# VOFA 导出的 I0/I1/... 列可以按 0 基下标选择
python Tools/chassis_id/j_identify.py log.csv --time-col 3 --torque-col 1 --omega-col 2 --time-unit ms
```

常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--time-col` / `--torque-col` / `--omega-col` | `time_s` / `torque_nm` / `omega_rad_s` | 列名（大小写不敏感）或 0 基列下标 |
| `--time-unit` | `s` | `s` 或 `ms` |
| `--threshold-frac` | 0.10 | 以峰值在绝对值中的比例作为脉冲检测阈值 |
| `--min-pulse-ms` | 10 | 短于该时长的毛刺忽略 |
| `--pre-ms` / `--post-ms` | 20 / 20 | 脉冲前后估计 ω 的窗口长度 |
| `--min-domega` | 0.05 | `|Δω|` 小于该值的脉冲忽略，单位 rad/s |

## 输出了什么

每个被接受的脉冲会输出：

```text
#    start_s      end_s    impulse_Nms   domega_rad_s    J_kg_m2
```

以及所有脉冲的 `median`、`mean`、`stdev`。建议优先看 **median**：单个脉冲容易受噪声、摩擦和电流量化影响。
脚本会在积分时向脉冲两侧各多取一个采样点，避免把上升/下降沿的半个采样间隔丢掉。

## 采集建议

1. 让底盘可以在纯 yaw 方向自由转动，轮子离地或放在低摩擦 yaw 转台上；用 BMI088 的 z 轴陀螺记录 `omega_rad_s`。
2. 旁路速度环和功率限制（或至少用实际电流反馈计算 `torque_nm`），给四轮纯 yaw 开环电流脉冲。
3. 正、负方向各做 3～5 次，脉冲例如 30～80 ms，脉冲之间留足够安静时间（大于 `--pre-ms` 和 `--post-ms`）。
4. 采样率建议 ≥200 Hz，500 Hz 以上更稳；脉冲幅值要让 Δω 明显高于 `--min-domega`，但又不要打滑或撞限幅。
5. 导出 CSV 后运行脚本；结果和双线扭摆/CAD 的刚体 Izz 对比一下。表中每脉冲的离散度大，多半是阻尼、脉冲太长或前后窗口内有别的东西在动。

## 适用范围与注意

- 脚本假设数据由短矩形 torque 脉冲组成，**不处理正弦扫频**。
- 脉冲期间的轴承/轮端阻尼会被忽略，因此结果会略偏大；脉冲越短、采样率越高越好。
- 如果测试时轮子着地，测得的是包含轮端阻尼/滑移等因素的等效惯量，不等同于纯刚体 Izz；做前馈时先和扭摆/CAD 结果对照，并在实车上验证。
- 脚本不会修改固件，也不会读取或控制 DAP。
