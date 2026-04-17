function main_run_all()
%MAIN_RUN_ALL 一键示例：导入 data/*.csv，生成论文用图与表（>=6 图，>=2 表）
% 在 MATLAB 中：cd 到 matlab_analysis 目录后运行 main_run_all

root = fileparts(mfilename('fullpath'));
addpath(root);
simDir = fullfile(root, 'simulink');
if isfolder(simDir)
    addpath(simDir);
end

figDir = fullfile(root, 'figures');
tabDir = fullfile(root, 'tables');
if ~isfolder(figDir), mkdir(figDir); end
if ~isfolder(tabDir), mkdir(tabDir); end

close all;

allFigs = [];

%% --- 延迟（事件法）---
lat = import_csv(fullfile(root, 'data', 'example_latency.csv'), 'mode', 'latency');
resLat = analyze_latency(lat.table, 'title_prefix', '[示例] ');
writetable(resLat.stats_table, fullfile(tabDir, 'latency_stats.csv'));
save(fullfile(tabDir, 'latency_stats.mat'), 'resLat', '-v7.3');
allFigs = [allFigs, resLat.figures];

%% --- 控制周期抖动 ---
jitIn = import_csv(fullfile(root, 'data', 'example_control_timestamps.csv'), 'mode', 'timing');
resJit = analyze_timing_jitter(jitIn.t_sec, 'nominal_dt', 0.005, 'title_prefix', '[示例] ');
writetable(resJit.stats_table, fullfile(tabDir, 'jitter_stats.csv'));
save(fullfile(tabDir, 'jitter_stats.mat'), 'resJit', '-v7.3');
allFigs = [allFigs, resJit.figures];

%% --- 跟踪误差 ---
trk = import_csv(fullfile(root, 'data', 'example_tracking.csv'), 'mode', 'tracking');
resTrk = analyze_tracking_error(trk.table, 'title_prefix', '[示例] ');
writetable(resTrk.table, fullfile(tabDir, 'tracking_rmse.csv'));
save(fullfile(tabDir, 'tracking_rmse.mat'), 'resTrk', '-v7.3');
allFigs = [allFigs, resTrk.figures];

%% --- 重复时间戳演示（mean / last 对比图）---
dup = readtable(fullfile(root, 'data', 'example_duplicate_timestamps.csv'));
[tLast, TLast] = preprocess_timebase(dup.t_sec, dup, 'duplicate_policy', 'last');
[tMean, TMean] = preprocess_timebase(dup.t_sec, dup, 'duplicate_policy', 'mean');
fDup = figure('Color', 'w', 'Name', 'duplicate_policy_demo');
plot(dup.t_sec, dup.value, 'ko', 'DisplayName', '原始'); hold on; grid on
stairs(tLast, TLast.value, 'b-', 'LineWidth', 1.2, 'DisplayName', 'last');
stairs(tMean, TMean.value, 'r-', 'LineWidth', 1.2, 'DisplayName', 'mean');
xlabel('t (s)'); ylabel('value');
title('[示例] 重复时间戳合并策略');
legend('Location', 'best');
hold off
allFigs(end+1) = fDup;

%% --- 导出图像 ---
export_figs(allFigs, figDir);

fprintf('完成：图 %d 张 -> %s\n', numel(allFigs), figDir);
fprintf('完成：表 -> %s（latency_stats.csv, jitter_stats.csv, tracking_rmse.csv 及 .mat）\n', tabDir);

%% --- Simulink 参数扫描（可选）---
if license('test', 'Simulink')
    try
        run_param_sweep(simDir);
    catch ME
        warning('Simulink 扫描跳过: %s', ME.message);
    end
else
    fprintf('未检测到 Simulink 许可证，跳过参数扫描。\n');
end
end
