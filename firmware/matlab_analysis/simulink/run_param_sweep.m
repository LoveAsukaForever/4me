function run_param_sweep(simDir)
%RUN_PARAM_SWEEP 扫描 PI 增益 Kp，输出 ISE/IAE 指标表（需 Simulink）

arguments
    simDir (1, :) char
end

slxPath = create_chassis_first_order(simDir);
mdl = 'chassis_first_order';
load_system(slxPath);

Kgrid = linspace(0.4, 2.2, 6);
isev = zeros(size(Kgrid));
iaev = zeros(size(Kgrid));
overshoot = zeros(size(Kgrid));

for i = 1:numel(Kgrid)
    Kp = Kgrid(i);
    set_param([mdl, '/PID'], 'P', num2str(Kp));
    simOut = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    y = simOut.yout;
    if isa(y, 'Simulink.SimulationData.Dataset') && y.numElements >= 1
        try
            ts = y{1}.Values;
        catch
            ts = y.getElement(1).Values;
        end
        t = ts.Time;
        data = ts.Data;
    elseif isa(y, 'timeseries')
        t = y.Time;
        data = y.Data;
    else
        error('yout 格式非预期，请检查 Out1 配置。');
    end
    if isduration(t)
        t = seconds(t);
    end
    t = double(t(:));
    data = double(data(:));
    r = double(t >= 0.2); % 与 Step 块一致
    e = r - data;
    isev(i) = trapz(t, e.^2);
    iaev(i) = trapz(t, abs(e));
    yss = mean(data(t > 3.5));
    overshoot(i) = max(0, (max(data) - yss) / max(yss, 1e-6));
end

T = table(Kgrid(:), isev(:), iaev(:), overshoot(:), ...
    'VariableNames', {'Kp', 'ISE', 'IAE', 'overshoot_rel'});

tabDir = fullfile(fileparts(simDir), 'tables');
if ~isfolder(tabDir)
    mkdir(tabDir);
end
writetable(T, fullfile(tabDir, 'param_sweep_chassis.csv'));
save(fullfile(tabDir, 'param_sweep_chassis.mat'), 'T', '-v7.3');

fprintf('参数扫描完成：%s\n', fullfile(tabDir, 'param_sweep_chassis.csv'));

close_system(mdl, 0);
end
