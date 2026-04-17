function out = import_csv(csvPath, varargin)
%IMPORT_CSV 读取 CSV 为 table，并做时间列标准化（秒 double）
% out = import_csv(path)
% out = import_csv(path, 'mode', 'auto'|'latency'|'tracking'|'timing'|'raw')
% 输出结构体：.table  .t_sec  .mode  .source

ip = inputParser;
addParameter(ip, 'mode', 'auto', @(s) ischar(s) || isstring(s));
addParameter(ip, 'duplicate_policy', 'last', @(s) ischar(s) || isstring(s));
parse(ip, varargin{:});
mode = lower(string(ip.Results.mode));
policy = char(lower(string(ip.Results.duplicate_policy)));

assert(isfile(csvPath), '文件不存在: %s', csvPath);
try
    T = readtable(csvPath, 'VariableNamingRule', 'preserve');
catch
    T = readtable(csvPath);
end

% 时间列名兼容
if ismember('t_sec', T.Properties.VariableNames)
    tcol = 't_sec';
elseif ismember('t', T.Properties.VariableNames)
    tcol = 't';
    T.t_sec = T.t;
else
    error('CSV 需包含列 t_sec 或 t');
end

if mode == "auto"
    vn = string(T.Properties.VariableNames);
    if all(ismember(["action_flag", "board_code"], vn))
        mode = "latency";
    elseif all(ismember(["vx_cmd", "vx_est"], vn)) || ...
            (all(ismember(["vx_cmd"], vn)) && all(ismember(["twist_linear_x"], vn)))
        mode = "tracking";
    elseif width(T) == 1 || (width(T) == 2 && ismember('value', vn))
        mode = "timing";
    else
        mode = "raw";
    end
end

% 跟踪：支持导出列 twist_* 作为估计速度
if mode == "tracking"
    if ~ismember('vx_est', T.Properties.VariableNames) && ismember('twist_linear_x', T.Properties.VariableNames)
        T.vx_est = T.twist_linear_x;
    end
    if ~ismember('vy_est', T.Properties.VariableNames) && ismember('twist_linear_y', T.Properties.VariableNames)
        T.vy_est = T.twist_linear_y;
    end
    if ~ismember('wz_est', T.Properties.VariableNames) && ismember('twist_angular_z', T.Properties.VariableNames)
        T.wz_est = T.twist_angular_z;
    end
    if ~ismember('vx_cmd', T.Properties.VariableNames) && ismember('linear_x', T.Properties.VariableNames)
        T.vx_cmd = T.linear_x;
        T.vy_cmd = T.linear_y;
        T.wz_cmd = T.angular_z;
    end
end

t_raw = double(T.(tcol));
if width(T) <= 1 && mode == "timing"
    [t_sec] = preprocess_timebase(t_raw);
    T = table(t_sec, 'VariableNames', {'t_sec'});
else
    [t_sec, T2] = preprocess_timebase(t_raw, T, 'duplicate_policy', policy);
    T = T2;
    T.t_sec = t_sec;
end

% 单调性警告
dt = diff(T.t_sec);
if any(dt <= 0)
    warning('import_csv:NonMonotonic', '时间戳在预处理后仍非严格递增，请检查源数据。');
end

out = struct();
out.source = csvPath;
out.mode = char(mode);
out.table = T;
out.t_sec = T.t_sec;
end
