# MATLAB 侧仿真与作图（可选）

**毕设第 4 章完整分析流水线**（延迟/抖动/跟踪/Simulink 扫描）见上级目录 **`matlab_analysis/README.md`**，入口 `matlab_analysis/main_run_all.m`。

不依赖 ROS/Gazebo：用 **平面运动学** 积分 `vx, vy, wz`（与 `/cmd_vel` 常见语义一致），得到位姿轨迹，用于第 4 章示意图或与控制对比。

## 运行

在 MATLAB 中打开本目录，执行：

```matlab
demo_cmd_vel_trajectory
```

## 与实验数据衔接

1. 用 `rosbag` 或 `scripts/chapter4_rosbag_plot.py` 导出含时间、`vx`（或 `linear.x`）、`wz`（或 `angular.z`）的 CSV。  
2. 在 `demo_cmd_vel_trajectory.m` 中改为 `use_csv = true` 并填写 `csv_file`（需按你 CSV 列名微调 `readmatrix` 列索引）。

## Simulink

若学校授权 **Simulink / Simscape / Robotics Toolbox**，可把同一运动学做成 **Subsystem**，便于画框图；本仓库仅提供脚本级最小示例，避免版本绑定。
