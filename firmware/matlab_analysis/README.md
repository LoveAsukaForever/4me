# 第 4 章：MATLAB 仿真与性能分析流水线

本目录提供 **数据导入 → 延迟/抖动/跟踪误差分析 → 出图出表 →（可选）Simulink 参数扫描** 的可复现脚本，默认使用 `data/` 下示例 CSV，可在 **Windows + MATLAB R2023a** 下一键运行。

## 环境

- **MATLAB R2023a**（或更新），建议安装 **ROS Toolbox**（用于 `rosbagreader` 读 `.bag`）。
- **Simulink**（可选）：用于 `simulink/chassis_first_order.slx` 的自动生成与 `run_param_sweep.m`。
- 若无 ROS Toolbox / 无法读 bag：请用本目录 `tools/export_bag_topics.py`（需已配置 ROS 的 Python3 + `rosbag`）导出 CSV 再分析。

## 一键运行（验收）

在 MATLAB 中：

```matlab
cd('.../pj_batmin/matlab_analysis');  % 换成你的仓库路径
main_run_all
```

**期望结果**

- `figures/` 下 **≥6** 张图（`export_figs` 导出 **png + pdf**）。
- `tables/` 下至少：
  - `latency_stats.csv` / `.mat`
  - `jitter_stats.csv` / `.mat`
  - `tracking_rmse.csv` / `.mat`
- 若本机有 Simulink 许可证且仿真成功：额外 `param_sweep_chassis.csv` / `.mat`。

## 如何准备输入数据

### 1）ROS1 bag（推荐仿真/实机）

**录制（最小延迟分析）**（与 `docs/chapter4_metrics.md` 一致）：

```bash
rosbag record -O latency.bag /cmd_vel /action /board_action
```

**Gazebo 录包入口**（你侧已有）：`sim_tb3_record.launch` 中 `/robot2/cmd_vel`、`/cmd_vel`、`/odom`、`/joint_states` 等。

**导出 CSV（零 pandas，仅需 rosbag）**：

```bash
cd <仓库根>
python3 matlab_analysis/tools/export_bag_topics.py your.bag -o matlab_analysis/data/exported -t /robot2/cmd_vel -t /odom -t /cmd_vel -t /action -t /board_action
```

### 2）MATLAB 直接读 bag

```matlab
addpath('matlab_analysis');
bag = import_rosbag_to_mat('your.bag', 'topics', {'/odom','/robot2/cmd_vel'});
```

若报错，请改用上方 Python 导出。

### 3）跟踪误差：合并 cmd_vel + odom 导出 CSV

```matlab
addpath('matlab_analysis');
merged = import_merge_cmd_odom('data/exported/robot2_cmd_vel.csv', 'data/exported/odom.csv');
res = analyze_tracking_error(merged.table);
```

Python 导出列名与 `import_merge_cmd_odom.m` 约定一致（`linear_*`、`twist_*`）。

## CSV 列约定

| 用途 | 必需列 | 说明 |
|------|--------|------|
| 延迟事件 | `t_sec`, `action_flag`, `board_code` | 检测 **上升到** `cmd_level`（默认 3）与 `state_level`（默认 31）的沿，并按时间配对。 |
| 抖动 | `t_sec` | 单行时间戳序列（控制任务唤醒时刻等）。 |
| 跟踪 | `t_sec`, `vx_cmd`, `vy_cmd`, `wz_cmd`, `vx_est`, `vy_est`, `wz_est` | 也可用导出列 `linear_x`+`twist_linear_x` 等（见 `import_csv.m`）。 |

## 重复时间戳与时间轴

- `preprocess_timebase.m`：先排序；`duplicate_policy='last'`（默认）同一时刻 **保留最后样本**；`'mean'` 对数值列 **取平均**（详见代码注释）。
- 若预处理后仍非严格递增，会 `warning`。

## 各脚本职责

| 文件 | 作用 |
|------|------|
| `import_csv.m` | 读 CSV → `table`，自动识别 `latency` / `tracking` / `timing`。 |
| `import_rosbag_to_mat.m` | `rosbagreader` → 各话题 `timetable`（尽力解析常见消息）。 |
| `import_dataset.m` | 根据扩展名 `.bag`/`.csv` 自动分发。 |
| `import_merge_cmd_odom.m` | 合并 cmd 与 odom twist（`union` + 线性插值）。 |
| `analyze_latency.m` | 事件法延迟：mean/std/P50/P95/max + 直方图 + 时间线。 |
| `analyze_timing_jitter.m` | `dt=diff(t)`：min/mean/std/max + `dt(t)` 与直方图。 |
| `analyze_tracking_error.m` | RMSE/峰值 + 分量与范数误差曲线（默认 **odom.twist** 估计）。 |
| `export_figs.m` | 统一导出 `png`/`pdf`。 |
| `main_run_all.m` | 示例数据一键全流程。 |
| `simulink/create_chassis_first_order.m` | 程序化生成一阶惯性 + 饱和 + PI 闭环 `chassis_first_order.slx`。 |
| `simulink/run_param_sweep.m` | 扫描 `Kp`，输出 ISE/IAE/相对超调表。 |

## 论文表述注意

- **延迟**：使用 ROS 记录时间戳的相对差（与 `docs/chapter4_metrics.md` 一致），不声称 MCU 与 PC 墙钟绝对同步。
- **跟踪**：优先 `odom.twist`；若轮子打滑或协方差异常，差分位姿估计噪声更大（脚本注释与 `analyze_tracking_error` 的 `note` 字段）。

## 与仓库其他部分的关系

- 不改变 ROS 工程逻辑；Python 导出脚本放在 `matlab_analysis/tools/`。
- 根目录 `scripts/chapter4_rosbag_plot.py` 仍可作 **射球 DONE** 专用快速直方图；本目录提供更通用的 MATLAB 分析入口。
