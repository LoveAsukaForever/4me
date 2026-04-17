# rosserial `ros_lib`（本仓库已含最小生成结果）

本目录包含：

- `rosserial_client` 核心（`ros/`、`duration.cpp`、`time.cpp` 等）
- 由 `scripts/generate_rosserial_ros_lib.py` 生成的 `std_msgs`、`rosserial_msgs` 头文件（与 ROS Noetic 消息 MD5 一致）
- `STM32Hardware.h`：USART1 HAL 传输层声明（实现见 `Core/Src/ros_stm32_hardware.cpp`）
- `ros.h`：`NodeHandle_<STM32Hardware>`

若你修改了 `.msg` / 需要额外消息包，可在 **Ubuntu + ROS1** 下重新生成（或在本机用脚本 + 克隆依赖，见下）。

---

## 在 Ubuntu + ROS Noetic 上生成 `ros_lib`（官方方式）

```bash
sudo apt update
sudo apt install ros-noetic-rosserial ros-noetic-rosserial-client ros-noetic-rosserial-python

mkdir -p ~/ws/src && cd ~/ws
# 可选：把本仓库拷到 Ubuntu，例如 ~/ws/src/pj_batmin
source /opt/ros/noetic/setup.bash

# 输出到工程 ThirdParty/ros_lib（会生成大量包；也可输出到临时目录再只拷贝需要的包）
rosrun rosserial_client make_libraries ~/pj_batmin/ThirdParty/ros_lib
```

生成后需保留/合并本仓库的 **`STM32Hardware.h`、`ros.h`、`ros_stm32_hardware.cpp`**，否则 STM32 侧没有 UART 绑定。

更可控的做法：只依赖 `std_msgs` + `rosserial_msgs` 时，使用本仓库的 **`scripts/generate_rosserial_ros_lib.py`**（见脚本内说明，需旁路克隆 `genmsg`、`std_msgs`、`rosserial`）。

---

## PC 端连接（与固件 `usart.c` 中波特率一致，默认 115200）

```bash
source /opt/ros/noetic/setup.bash
rosrun rosserial_python serial_node.py /dev/ttyUSB0 _baud:=115200
```

查看话题：

```bash
rostopic list
rostopic echo /robot_state
rostopic pub /motor_target std_msgs/String "data: 'P=120.0,V=35.0'" -r 1
```

**说明：** 本项目为 **ROS1 rosserial**。若使用 ROS2，请改用 **micro-ROS**，不要用 `rosserial_python`。

---

## CMake

```bash
cmake -B build -DENABLE_ROSSERIAL=ON
cmake --build build
```

关闭 rosserial 时：`-DENABLE_ROSSERIAL=OFF`（默认），USART1 恢复明文行协议 `uart_cmd_rx` + 周期状态帧。
