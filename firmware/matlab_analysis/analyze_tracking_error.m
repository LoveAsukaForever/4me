function res = analyze_tracking_error(T, varargin)
%ANALYZE_TRACKING_ERROR 期望速度 vs 估计速度，RMSE/峰值/曲线
% T 含 t_sec, vx_cmd, vy_cmd, wz_cmd, vx_est, vy_est, wz_est

ip = inputParser;
addParameter(ip, 'title_prefix', '', @ischar);
addParameter(ip, 'use_pose_diff', false, @islogical);
parse(ip, varargin{:});

assert(istable(T) || istimetable(T));
if istimetable(T)
    T = timetable2table(T);
end
req = {'t_sec', 'vx_cmd', 'vy_cmd', 'wz_cmd', 'vx_est', 'vy_est', 'wz_est'};
for k = 1:numel(req)
    assert(ismember(req{k}, T.Properties.VariableNames), '缺列: %s', req{k});
end

t = double(T.t_sec);
ex = double(T.vx_cmd - T.vx_est);
ey = double(T.vy_cmd - T.vy_est);
ez = double(T.wz_cmd - T.wz_est);
ev = sqrt(ex.^2 + ey.^2 + ez.^2);

rmse_x = sqrt(mean(ex.^2, 'omitnan'));
rmse_y = sqrt(mean(ey.^2, 'omitnan'));
rmse_z = sqrt(mean(ez.^2, 'omitnan'));
rmse_vec = sqrt(mean(ev.^2, 'omitnan'));

res = struct();
res.rmse_vx = rmse_x;
res.rmse_vy = rmse_y;
res.rmse_vw = rmse_z;
res.rmse_vec = rmse_vec;
res.peak_abs_vx = max(abs(ex), [], 'omitnan');
res.peak_abs_vy = max(abs(ey), [], 'omitnan');
res.peak_abs_vw = max(abs(ez), [], 'omitnan');
res.peak_vec = max(ev, [], 'omitnan');
res.table = table(rmse_x, rmse_y, rmse_z, rmse_vec, ...
    res.peak_abs_vx, res.peak_abs_vy, res.peak_abs_vw, res.peak_vec, ...
    'VariableNames', {'RMSE_vx', 'RMSE_vy', 'RMSE_wz', 'RMSE_vec', ...
    'PeakAbs_vx', 'PeakAbs_vy', 'PeakAbs_wz', 'Peak_vec'});

% 图1~3：分量误差
f1 = figure('Color', 'w', 'Name', 'track_err_vx');
plot(t, ex, 'LineWidth', 1.0); grid on
xlabel('t (s)'); ylabel('e_{vx} (m/s)');
title([ip.Results.title_prefix, '纵向速度误差']);

f2 = figure('Color', 'w', 'Name', 'track_err_vy');
plot(t, ey, 'LineWidth', 1.0); grid on
xlabel('t (s)'); ylabel('e_{vy} (m/s)');
title([ip.Results.title_prefix, '横向速度误差']);

f3 = figure('Color', 'w', 'Name', 'track_err_wz');
plot(t, ez, 'LineWidth', 1.0); grid on
xlabel('t (s)'); ylabel('e_{\omega} (rad/s)');
title([ip.Results.title_prefix, '角速度误差']);

% 图4：合成误差模长
f4 = figure('Color', 'w', 'Name', 'track_err_norm');
plot(t, ev, 'LineWidth', 1.0); grid on
xlabel('t (s)'); ylabel('|e| (组合)');
title([ip.Results.title_prefix, '速度误差范数']);

note = '估计来自 odom.twist；若打滑或协方差大，可改用位姿差分（use_pose_diff=true 需额外列）';
if ip.Results.use_pose_diff
    note = '使用位姿差分估计（噪声与奇异性风险更高）';
end

res.figures = [f1, f2, f3, f4];
res.note = note;
end
