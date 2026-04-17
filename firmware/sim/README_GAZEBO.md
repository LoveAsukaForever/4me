# Gazebo 仿真说明

**完整可启动的 launch 已放在上位机仓库** `badminton_robot-master` 的 `move_control/launch/` 下，并配有根目录 **`SIMULATION.md`**（依赖、`roslaunch` 命令、录包路径）。

本目录 `pj_batmin/sim/` 仅作下位机侧交叉引用；仿真与 `/robot2/cmd_vel` 桥接请以该文档为准。

## 上位机路径（按你本机）

`E:\gradesign_draft\badminton_robot-master\badminton_robot-master\SIMULATION.md`

## 快速命令（在上位机 catkin 工作空间）

```bash
roslaunch move_control sim_tb3_teleop.launch
roslaunch move_control sim_tb3_record.launch bag:=/tmp/tb3_run1
```

第 4 章 rosbag / Python 作图仍可与 `docs/chapter4_metrics.md`、`scripts/chapter4_rosbag_plot.py` 配合使用。
