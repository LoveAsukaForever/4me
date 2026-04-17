function slxPath = create_chassis_first_order(simDir)
%CREATE_CHASSIS_FIRST_ORDER 程序化生成一阶惯性 + 饱和 + PI 的最小闭环模型
% 输出：simDir/chassis_first_order.slx

arguments
    simDir (1, :) char
end

mdl = 'chassis_first_order';
slxPath = fullfile(simDir, [mdl, '.slx']);

if ~isfolder(simDir)
    mkdir(simDir);
end

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end

if isfile(slxPath)
    open_system(slxPath);
    return
end

new_system(mdl);
open_system(mdl);
set_param(mdl, 'Solver', 'ode4', 'FixedStep', '0.001', 'StopTime', '4');

add_block('simulink/Sources/Step', [mdl, '/Ref']);
try
    set_param([mdl, '/Ref'], 'Position', [30, 55, 60, 85], 'Time', '0.2', 'After', '1', 'Before', '0');
catch
    set_param([mdl, '/Ref'], 'Position', [30, 55, 60, 85], 'Time', '0.2', 'InitialValue', '0', 'FinalValue', '1');
end

add_block('simulink/Math Operations/Sum', [mdl, '/Sum_err']);
set_param([mdl, '/Sum_err'], 'Position', [110, 52, 140, 88], 'Inputs', '+-');

add_block('simulink/Continuous/PID Controller', [mdl, '/PID']);
set_param([mdl, '/PID'], 'Position', [180, 48, 240, 92], 'P', '1.2', 'I', '0.6', 'D', '0', 'N', '100');

add_block('simulink/Discontinuities/Saturation', [mdl, '/Sat']);
set_param([mdl, '/Sat'], 'Position', [280, 55, 320, 85], 'UpperLimit', '1', 'LowerLimit', '-1');

add_block('simulink/Continuous/Transfer Fcn', [mdl, '/Plant']);
set_param([mdl, '/Plant'], 'Position', [360, 50, 430, 90], 'Numerator', '[1]', 'Denominator', '[0.35 1]');

add_block('simulink/Sinks/Out1', [mdl, '/Out']);
set_param([mdl, '/Out'], 'Position', [480, 60, 510, 80]);

add_line(mdl, 'Ref/1', 'Sum_err/1');
add_line(mdl, 'Plant/1', 'Sum_err/2');
add_line(mdl, 'Sum_err/1', 'PID/1');
add_line(mdl, 'PID/1', 'Sat/1');
add_line(mdl, 'Sat/1', 'Plant/1');
add_line(mdl, 'Plant/1', 'Out/1');

set_param(mdl, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveTime', 'on', 'TimeSaveName', 'tout');

save_system(mdl, slxPath);
end
