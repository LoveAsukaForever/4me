function out = import_merge_cmd_odom(cmdCsv, odomCsv, varargin)
%IMPORT_MERGE_CMD_ODOM 合并 cmd_vel 与 odom 导出 CSV，生成跟踪分析用 table
% 时间轴 union + 线性插值（odom twist 作为估计）

ip = inputParser;
addParameter(ip, 'duplicate_policy', 'last', @ischar);
parse(ip, varargin{:});

c = import_csv(cmdCsv, 'mode', 'raw', 'duplicate_policy', ip.Results.duplicate_policy);
o = import_csv(odomCsv, 'mode', 'raw', 'duplicate_policy', ip.Results.duplicate_policy);

Tc = c.table;
To = o.table;
assert(ismember('t_sec', Tc.Properties.VariableNames));
assert(ismember('t_sec', To.Properties.VariableNames));

if ~ismember('vx_cmd', Tc.Properties.VariableNames)
    assert(all(ismember({'linear_x', 'linear_y', 'angular_z'}, Tc.Properties.VariableNames)));
    Tc.vx_cmd = Tc.linear_x; Tc.vy_cmd = Tc.linear_y; Tc.wz_cmd = Tc.angular_z;
end
if ~ismember('vx_est', To.Properties.VariableNames)
    assert(all(ismember({'twist_linear_x', 'twist_linear_y', 'twist_angular_z'}, To.Properties.VariableNames)));
    To.vx_est = To.twist_linear_x; To.vy_est = To.twist_linear_y; To.wz_est = To.twist_angular_z;
end

ttC = timetable(seconds(Tc.t_sec), Tc.vx_cmd, Tc.vy_cmd, Tc.wz_cmd, 'VariableNames', {'vx_cmd', 'vy_cmd', 'wz_cmd'});
ttO = timetable(seconds(To.t_sec), To.vx_est, To.vy_est, To.wz_est, 'VariableNames', {'vx_est', 'vy_est', 'wz_est'});
ttM = synchronize(ttC, ttO, 'union', 'linear');

T = timetable2table(ttM);
T.t_sec = seconds(T.Time);
T.Time = [];

out = struct();
out.source = sprintf('%s + %s', cmdCsv, odomCsv);
out.mode = 'tracking';
out.table = T;
out.t_sec = T.t_sec;
end
