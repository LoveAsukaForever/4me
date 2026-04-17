# 第 4 章性能数据：采集与作图（最小流程）

MCU 与 ROS 时钟不同源时，端到端延迟采用 **ROS 时间戳的相对差**（发令时刻 vs 收到 `/board_action` 时刻），不在此文档中声称绝对墙钟同步。

## 1. 通信延迟（命令 → 状态回传）

1. 终端 A 启动 `serial_hw_node`（见仓库根目录 `PROTOCOL.md` 中的参数说明）。
2. 终端 B 录制：

```bash
rosbag record -O latency.bag /cmd_vel /action /board_action
```

3. 终端 C 发阶跃（示例）：

```bash
rostopic pub -1 /action move_control/ActionMsg "{action_flag: 3}"
```

4. 用 `scripts/chapter4_rosbag_plot.py` 从 bag 导出 CSV 并画直方图（脚本内注释可调话题名）。

## 2. 控制周期抖动（FreeRTOS）

固件在 `MotorControlTask` 中统计相邻两次循环 `xTaskGetTickCount()` 间隔与标称 5 ms 的偏差，全局变量（可在 CubeIDE **Live Expressions** 中观察）：

- `g_motorPeriodJitterMinTicks` / `g_motorPeriodJitterMaxTicks`
- `g_motorPeriodJitterLastErrTicks`
- `g_motorPeriodJitterSampleCount`

论文中可写：在稳态下记录一段时间内的 min/avg/max（avg 可由 `sum(err)/count` 扩展，当前固件仅 min/max/last）。

## 3. 射球动作时序

同一 `rosbag` 中根据 `/action` 与 `/board_action` 的跳变打时间戳：进入 `action_flag=3` → 收到 `30`（SHOOT_ACTIVE）→ 收到 `31`（SHOOT_DONE）或 `255`（FAULT）。脚本中可输出各段间隔到 CSV。

## 4. MATLAB（可选）

将脚本生成的 `*.csv` 用 `readtable` 读入，`histogram()` 画延迟分布，`plot()` 画状态机时序条。

仓库内 **`matlab/demo_cmd_vel_trajectory.m`**：不依赖 ROS，用 `vx,vy,wz` 做平面运动学积分并画图；见 **`matlab/README.md`**。
