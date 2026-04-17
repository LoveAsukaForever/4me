function res = analyze_latency(T, varargin)
%ANALYZE_LATENCY 事件对齐：命令上升沿 -> 状态上升沿，统计响应延迟
% T 需含 t_sec 与 cmd/state 列（默认 action_flag, board_code）
% 名值：'cmd_var','state_var','cmd_level',3,'state_level',31

ip = inputParser;
addParameter(ip, 'cmd_var', 'action_flag', @ischar);
addParameter(ip, 'state_var', 'board_code', @ischar);
addParameter(ip, 'cmd_level', 3, @isnumeric);
addParameter(ip, 'state_level', 31, @isnumeric);
addParameter(ip, 'title_prefix', '', @ischar);
parse(ip, varargin{:});

assert(istable(T) || istimetable(T));
if istimetable(T)
    T = timetable2table(T);
end
assert(ismember('t_sec', T.Properties.VariableNames));

cmd = double(T.(ip.Results.cmd_var));
st = double(T.(ip.Results.state_var));
t = double(T.t_sec);

cl = ip.Results.cmd_level;
sl = ip.Results.state_level;

prev_c = [cmd(1); cmd(1:end-1)];
rising_cmd = (cmd == cl) & (prev_c ~= cl);
prev_s = [st(1); st(1:end-1)];
rising_st = (st == sl) & (prev_s ~= sl);

t_cmd = t(rising_cmd);
t_st = t(rising_st);

pairs_cmd = [];
pairs_st = [];
ip_st = 1;
for ic = 1:numel(t_cmd)
    while ip_st <= numel(t_st) && t_st(ip_st) <= t_cmd(ic)
        ip_st = ip_st + 1;
    end
    if ip_st > numel(t_st)
        break
    end
    pairs_cmd(end+1) = t_cmd(ic); %#ok<AGROW>
    pairs_st(end+1) = t_st(ip_st); %#ok<AGROW>
    ip_st = ip_st + 1;
end

if isempty(pairs_cmd)
    t_resp = zeros(0, 1);
else
    t_resp = pairs_st(:) - pairs_cmd(:);
end

stats = local_stats(t_resp);
res = struct();
res.t_cmd = pairs_cmd(:);
res.t_state = pairs_st(:);
res.t_resp = t_resp;
res.stats = stats;
res.stats_table = table(stats.mean, stats.std, stats.p50, stats.p95, stats.max, stats.n, ...
    'VariableNames', {'mean_s', 'std_s', 'p50_s', 'p95_s', 'max_s', 'n_events'});

% --- 图1：直方图 ---
f1 = figure('Color', 'w', 'Name', 'latency_hist');
if isempty(t_resp)
    text(0.5, 0.5, '无可用事件对', 'HorizontalAlignment', 'center');
    axis off
else
    histogram(t_resp * 1000, 20, 'FaceColor', [0.2 0.45 0.7]);
    grid on
    xlabel('响应延迟 (ms)');
    ylabel('计数');
    title([ip.Results.title_prefix, '命令→状态 延迟分布']);
end

% --- 图2：事件时间线 ---
f2 = figure('Color', 'w', 'Name', 'latency_timeline');
hold on; grid on
if ~isempty(t_cmd)
    stem(t_cmd, ones(size(t_cmd)), 'b', 'Marker', 'none', 'DisplayName', '命令沿');
end
if ~isempty(t_st)
    stem(t_st, 1.15 * ones(size(t_st)), 'r', 'Marker', 'none', 'DisplayName', '状态沿');
end
if ~isempty(pairs_cmd)
    for k = 1:numel(pairs_cmd)
        plot([pairs_cmd(k), pairs_st(k)], [0.9, 0.9], 'k-', 'LineWidth', 0.8);
    end
end
ylim([0.7 1.3]);
xlabel('t (s)');
title([ip.Results.title_prefix, '事件时刻与配对区间']);
legend('Location', 'best');
hold off

res.figures = [f1, f2];
end

function s = local_stats(x)
x = x(:);
if isempty(x)
    s = struct('mean', NaN, 'std', NaN, 'p50', NaN, 'p95', NaN, 'max', NaN, 'n', 0);
    return
end
s.mean = mean(x);
s.std = std(x);
s.p50 = prctile(x, 50);
s.p95 = prctile(x, 95);
s.max = max(x);
s.n = numel(x);
end
