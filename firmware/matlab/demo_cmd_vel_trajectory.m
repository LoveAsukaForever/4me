% demo_cmd_vel_trajectory.m
% 最小运动学仿真：车体速度 (vx,vy,wz) 在世界系下为
%   dx/dt = vx*cos(yaw) - vy*sin(yaw)
%   dy/dt = vx*sin(yaw) + vy*cos(yaw)
%   dyaw/dt = wz
% 与常见 geometry_msgs/Twist 在 base_link 下定义一致（平面近似）。

clear; clc; close all;

%% --- 模式：合成指令 或 读 CSV ---
use_csv = false;
csv_file = fullfile(fileparts(mfilename('fullpath')), '..', 'docs', 'example_twist.csv');

Ts = 0.01;
t = (0:Ts:5)';

if ~use_csv
  vx = zeros(size(t));
  vy = zeros(size(t));
  wz = zeros(size(t));
  % 0~1 s 静止；1~3 s 前进 + 慢转；3~5 s 仅旋转
  m1 = t >= 1 & t < 3;
  m2 = t >= 3 & t <= 5;
  vx(m1) = 0.25;
  wz(m1) = 0.15;
  wz(m2) = 0.4;
else
  M = readmatrix(csv_file);
  % 约定：第1列时间(s)，第2列 vx，第3列 vy，第4列 wz；按你的 CSV 改下标
  t = M(:, 1);
  vx = M(:, 2);
  vy = M(:, 3);
  wz = M(:, 4);
  Ts = median(diff(t));
end

N = numel(t);
x = zeros(N, 1);
y = zeros(N, 1);
yaw = zeros(N, 1);

for k = 2:N
  dt = t(k) - t(k-1);
  if dt <= 0
    dt = Ts;
  end
  c = cos(yaw(k-1));
  s = sin(yaw(k-1));
  x(k) = x(k-1) + (vx(k-1)*c - vy(k-1)*s) * dt;
  y(k) = y(k-1) + (vx(k-1)*s + vy(k-1)*c) * dt;
  yaw(k) = yaw(k-1) + wz(k-1) * dt;
end

figure('Color', 'w');
subplot(2, 1, 1);
plot(x, y, 'LineWidth', 1.2);
axis equal; grid on;
xlabel('x (m)'); ylabel('y (m)');
title('MATLAB kinematic trajectory (vx, vy, wz in body frame)');

subplot(2, 1, 2);
plot(t, vx, t, wz, 'LineWidth', 1.1); grid on;
xlabel('t (s)'); legend('vx','wz');
title('Inputs');

fprintf('Done. Final pose: x=%.3f y=%.3f yaw=%.3f rad\n', x(end), y(end), yaw(end));
