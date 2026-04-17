# serial_hw ↔ STM32 二进制串口协议（pj_batmin）

- **默认**：CMake 选项 `ENABLE_ROSSERIAL=OFF`（`ROS_BRIDGE_ENABLE_ROSSERIAL=0`），USART1 仅解析本二进制帧，**不**与文本行协议混用。
- **开启 rosserial**：`cmake -DENABLE_ROSSERIAL=ON ..` → 同一 UART 由 rosserial 占用，`uart_cmd_rx` 二进制解析关闭。

## 帧格式

`0xFC 0xFB | msg_id | len | payload[len] | crc_hi crc_lo | 0xFD 0xFE`

CRC-16/CCITT-FALSE，覆盖从 `0xFC` 到 payload 末尾的所有字节。

## 下发（PC → MCU）

| msg_id | len | payload |
|--------|-----|---------|
| 0x01 | 12 | `vx, vy, wz` 三个 float，小端 |
| 0x02 | 1 | `uint8 action_flag`：0 空闲，1 规划，2 捡球，3 射球 |

## 上行（MCU → PC，`SerialHW::processMessage`）

| msg_id | len | payload |
|--------|-----|---------|
| 0x02 | 1 | 状态码：`10` 规划中 / `20` 捡球中 / `30` 射球中 / `31` 射球完成 / `255` 故障 |

ROS 侧话题 **`/board_action` 为 `std_msgs::UInt8`**，以便 255 不会与 `Int8` 的 -1 混淆。

## 启动 serial_hw_node（上位机 catkin 工作空间）

```bash
source devel/setup.bash
# Linux/WSL 串口示例
roslaunch serial_hw run_serial_hw.launch serial_port:=/dev/ttyACM0
# Windows（在装有 ROS 的环境，如 WSL+USBIP 或虚拟机桥接）常见 COM 口：
# roslaunch serial_hw run_serial_hw.launch serial_port:=/dev/ttyS11
```

Launch 默认将节点订阅的 `/cmd_vel` remap 到 **`/robot2/cmd_vel`**（见 `run_serial_hw.launch`）。验证底盘时应对该话题发布线速度。

```bash
rostopic pub -r 10 /robot2/cmd_vel geometry_msgs/Twist "linear: {x: 0.1, y: 0.0, z: 0.0}
angular: {x: 0.0, y: 0.0, z: 0.0}"
rostopic pub -1 /action move_control/ActionMsg "{action_flag: 3}"
rostopic echo /board_action
```

CRC 错帧由 `uart_cmd_rx.c` 状态机在 CRC 不匹配时丢弃，**不会**调用 `HandleValidFrame`，因此不会 `xQueueOverwrite` 污染队列。

更多图表流程见 `docs/chapter4_metrics.md`。Gazebo 可启动仿真见上位机 **`badminton_robot-master/SIMULATION.md`**（`move_control/launch/sim_tb3_*.launch`）；下位机侧仅保留 `sim/README_GAZEBO.md` 交叉引用。
