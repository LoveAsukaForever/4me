function res = analyze_timing_jitter(t_sec, varargin)
%ANALYZE_TIMING_JITTER 控制周期抖动：dt=diff(t)，统计并绘图
% 输入 t_sec 为列向量（已排序更佳）

ip = inputParser;
addParameter(ip, 'nominal_dt', [], @(x) isnumeric(x) && (isempty(x) || isscalar(x)));
addParameter(ip, 'title_prefix', '', @ischar);
parse(ip, varargin{:});

t = double(t_sec(:));
t = sort(t);
dt = diff(t);
if isempty(dt)
    error('至少需要 2 个时间点');
end
t_mid = 0.5 * (t(1:end-1) + t(2:end));

stats = struct();
stats.dt_min = min(dt);
stats.dt_mean = mean(dt);
stats.dt_std = std(dt);
stats.dt_max = max(dt);
if ~isempty(ip.Results.nominal_dt) && ~isnan(ip.Results.nominal_dt)
    stats.nominal_dt = ip.Results.nominal_dt;
    stats.jitter_std_vs_nominal = std(dt - ip.Results.nominal_dt);
else
    stats.nominal_dt = NaN;
    stats.jitter_std_vs_nominal = NaN;
end
stats.n = numel(dt);
res = struct();
res.dt = dt;
res.t_mid = t_mid;
res.stats = stats;
res.stats_table = table(stats.dt_min, stats.dt_mean, stats.dt_std, stats.dt_max, ...
    stats.nominal_dt, stats.jitter_std_vs_nominal, stats.n, ...
    'VariableNames', {'dt_min_s', 'dt_mean_s', 'dt_std_s', 'dt_max_s', 'nominal_dt_s', 'jitter_std_vs_nominal', 'n_intervals'});

% 图1：dt(t)
f1 = figure('Color', 'w', 'Name', 'jitter_dt');
plot(t_mid, dt * 1000, 'LineWidth', 0.9);
grid on
xlabel('t (s)');
ylabel('\Delta t (ms)');
title([ip.Results.title_prefix, '控制/采样间隔']);

% 图2：直方图
f2 = figure('Color', 'w', 'Name', 'jitter_hist');
histogram(dt * 1000, 25, 'FaceColor', [0.65 0.35 0.15]);
grid on
xlabel('\Delta t (ms)');
ylabel('计数');
title([ip.Results.title_prefix, '\Delta t 分布']);

res.figures = [f1, f2];
end
