# Badminton robot — firmware + ROS (monorepo)

This repository combines:

- **`firmware/`** — STM32 project (`pj_batmin`): motor control, UART/binary protocol, optional rosserial bridge.
- **`ros_ws/`** — ROS1 catkin workspace sources (`badminton_robot-master`): `move_control` (FSM), `serial_hw`, planners, launch files, etc.

`ros_ws/build`, `devel`, and `install` are not copied in by default (regenerate with `catkin_make`). Rebuild after clone:

```bash
cd ros_ws
catkin_make
source devel/setup.bash
```

Firmware: open `firmware/` in STM32CubeIDE or build with your existing CMake/STM32 toolchain.
