clear; clc; close all;

% % 定义圆柱体尺寸参数
config;

theta = linspace(0, 2*pi, 100); 
x_length = linspace(0, L, 50);
[Theta, X] = meshgrid(theta, x_length);

% 计算 Y 和 Z 坐标
Y = R * cos(Theta);
Z = R * sin(Theta);

% 3. 绘制 3D 图形
figure('Name', '空间站工作空间', 'Color', 'w');
hold on; grid on;

% 定义 RGB 颜色数组
light_blue = [135, 206, 250] / 255;  % 浅蓝色 
dark_blue = [70, 130, 180] / 255;    % 深蓝色 

% 绘制圆柱体侧面
surf(X, Y, Z, 'FaceColor', light_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.2);

% 左端面 (X = 0)
fill3(zeros(size(theta)), R*cos(theta), R*sin(theta), light_blue, 'FaceAlpha', 0.2, 'EdgeColor', dark_blue);
% 右端面 (X = 4000)
fill3(L*ones(size(theta)), R*cos(theta), R*sin(theta), light_blue, 'FaceAlpha', 0.2, 'EdgeColor', dark_blue);
% 为了贴合图片，我们可以在中间画两个圆环示意轨道或机械臂基座范围
% plot3(zeros(size(theta)) + L/2 - 200, R*cos(theta), R*sin(theta), 'k-', 'LineWidth', 1.5);
% plot3(zeros(size(theta)) + L/2 + 200, R*cos(theta), R*sin(theta), 'k-', 'LineWidth', 1.5);

axis equal; 
xlabel('X 轴方向长度 (mm)', 'FontWeight', 'bold');
ylabel('Y 轴方向 (mm)', 'FontWeight', 'bold');
zlabel('Z 轴方向 (mm)', 'FontWeight', 'bold');
title('机械臂抓取工作范围', 'FontSize', 14);

% 设置坐标轴范围
xlim([-500, L+500]);
ylim([-R-500, R+500]);
zlim([-R-500, R+500]);

view(30, 30); 
hold off;