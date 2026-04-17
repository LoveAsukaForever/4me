function out = import_rosbag_to_mat(bagPath, varargin)
%IMPORT_ROSBAG_TO_MAT 使用 ROS Toolbox rosbagreader 读 bag，返回各话题 timetable
% out = import_rosbag_to_mat(bagPath)
% out = import_rosbag_to_mat(bagPath, 'topics', {"/odom","/robot2/cmd_vel"})
% 字段：.bag_path  .topics (struct)  .errors

ip = inputParser;
addParameter(ip, 'topics', {}, @iscell);
parse(ip, varargin{:});

assert(isfile(bagPath), 'bag 不存在: %s', bagPath);

out = struct('bag_path', bagPath, 'topics', struct(), 'errors', {{}});

try
    bag = rosbagreader(bagPath);
catch ME
    out.errors{end+1} = char(ME.message);
    error('无法打开 rosbag（需 ROS Toolbox）：%s\n请使用 tools/export_bag_topics.py 导出 CSV。', ME.message);
end

topicList = ip.Results.topics;
if isempty(topicList)
    % 默认常用话题
    topicList = {'/robot2/cmd_vel', '/cmd_vel', '/odom', '/action', '/board_action'};
end

for i = 1:numel(topicList)
    tp = topicList{i};
    safe = matlab.lang.makeValidName(strrep(strrep(tp, '/', '_'), '-', '_'));
    try
        sel = select(bag, Topic=tp);
    catch
        try
            sel = select(bag, 'Topic', tp);
        catch ME2
            out.errors{end+1} = sprintf('%s: %s', tp, ME2.message); %#ok<AGROW>
            continue
        end
    end
    if sel.NumMessages == 0
        out.errors{end+1} = sprintf('话题无消息: %s', tp);
        continue
    end
    try
        tt = readtimetable(sel);
        out.topics.(safe) = tt;
        continue
    catch
    end
    % 回退：readMessages + 手写时间
    [msgs, info] = readMessages(sel);
    tSec = local_message_times(sel, info, numel(msgs));
    out.topics.(safe) = local_msgs_to_timetable(tp, msgs, tSec);
end
end

function tSec = local_message_times(sel, info, n)
tSec = zeros(n, 1);
try
    ml = sel.MessageList;
    if istable(ml) && ismember('Time', ml.Properties.VariableNames)
        tv = ml.Time;
        if isduration(tv)
            tSec = seconds(tv(1:n));
        else
            tSec = double(tv(1:n));
        end
        return
    end
catch
end
if ~isempty(info) && isfield(info, 'Time')
    tv = info.Time;
    if isduration(tv)
        tSec = seconds(tv);
    else
        tSec = double(tv);
    end
    return
end
% 最后回退：等间隔占位
tSec = (0:n-1)' * 0.01;
end

function tt = local_msgs_to_timetable(topic, msgs, tSec)
% 将常见消息转为 timetable（列尽可能通用）
rows = numel(msgs);
if contains(topic, 'cmd_vel')
    vx = zeros(rows, 1); vy = zeros(rows, 1); vz = zeros(rows, 1);
    wx = zeros(rows, 1); wy = zeros(rows, 1); wzz = zeros(rows, 1);
    for k = 1:rows
        m = msgs{k};
        [vx(k), vy(k), vz(k), wx(k), wy(k), wzz(k)] = local_extract_twist(m);
    end
    tt = timetable(seconds(tSec), vx, vy, wzz, 'VariableNames', {'vx_cmd', 'vy_cmd', 'wz_cmd'});
    return
end
if contains(topic, 'odom')
    vxe = zeros(rows, 1); vye = zeros(rows, 1); wze = zeros(rows, 1);
    for k = 1:rows
        m = msgs{k};
        try
            vxe(k) = m.Twist.Twist.Linear.X;
            vye(k) = m.Twist.Twist.Linear.Y;
            wze(k) = m.Twist.Twist.Angular.Z;
        catch
            [vxe(k), vye(k), ~, ~, ~, wze(k)] = local_extract_twist(m);
        end
    end
    tt = timetable(seconds(tSec), vxe, vye, wze, 'VariableNames', {'vx_est', 'vy_est', 'wz_est'});
    return
end
if contains(topic, 'board_action') || contains(topic, 'action')
    data = zeros(rows, 1);
    for k = 1:rows
        m = msgs{k};
        if isprop(m, 'Data')
            data(k) = double(m.Data);
        elseif isprop(m, 'ActionFlag')
            data(k) = double(m.ActionFlag);
        else
            data(k) = NaN;
        end
    end
    tt = timetable(seconds(tSec), data, 'VariableNames', {'signal'});
    return
end
% 通用
tt = timetable(seconds(tSec), msgs, 'VariableNames', {'msg_cell'});
end

function [vx, vy, vz, wx, wy, wzz] = local_extract_twist(m)
vx = NaN; vy = NaN; vz = NaN; wx = NaN; wy = NaN; wzz = NaN;
try
    L = m.Linear;
    A = m.Angular;
    vx = double(L.X); vy = double(L.Y); vz = double(L.Z);
    wx = double(A.X); wy = double(A.Y); wzz = double(A.Z);
    return
catch
end
try
    L = m.Twist.Linear;
    A = m.Twist.Angular;
    vx = double(L.X); vy = double(L.Y); vz = double(L.Z);
    wx = double(A.X); wy = double(A.Y); wzz = double(A.Z);
catch
end
end
