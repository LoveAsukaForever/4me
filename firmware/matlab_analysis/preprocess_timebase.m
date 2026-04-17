function varargout = preprocess_timebase(t_in, varargin)
%PREPROCESS_TIMEBASE 时间轴：排序、重复时间戳合并（默认保留最后样本）
% [t_out] = preprocess_timebase(t_in)
% [t_out, T_out] = preprocess_timebase(t_in, T, 'duplicate_policy', 'last'|'mean')

duplicate_policy = 'last';
T = [];
if nargin >= 2 && istable(varargin{1})
    T = varargin{1};
    varargin = varargin(2:end);
end
ip = inputParser;
addParameter(ip, 'duplicate_policy', 'last', @(s) ismember(lower(string(s)), ["last", "mean"]));
parse(ip, varargin{:});
policy = char(lower(string(ip.Results.duplicate_policy)));

t = double(t_in(:));
[t_sorted, ord] = sort(t);
if isempty(T)
    T_sorted = [];
else
    T_sorted = T(ord, :);
end

% 仅时间向量：重复策略退化为 unique（合并重复时刻无意义）
if isempty(T_sorted)
    [t_out, ~] = unique(t_sorted, 'last');
    varargout{1} = t_out;
    return
end

if strcmp(policy, 'last')
    [t_out, ia] = unique(t_sorted, 'last');
    varargout{1} = t_out;
    varargout{2} = T_sorted(ia, :);
    return
end

% mean：同一时间戳对数值列取平均
[G, t_out] = findgroups(t_sorted);
vars = T_sorted.Properties.VariableNames;
T_out = table();
for k = 1:numel(vars)
    v = T_sorted.(vars{k});
    if isnumeric(v) || islogical(v)
        T_out.(vars{k}) = splitapply(@mean, v, G);
    else
        T_out.(vars{k}) = splitapply(@(x) x(end), v, G);
    end
end
varargout{1} = t_out;
varargout{2} = T_out;
end
