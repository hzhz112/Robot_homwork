close all;
clear;
clc;
addpath('RRT\');
global Link
ToDeg = 180/pi;
ToRad = pi/180;
addpath('visualization');
%% ========== 1. 初始化机器人与环境 ==========
fprintf('初始化机器人...\n');
% Build_7DOFRobot_Lnya; 
config;
% 定义圆柱体障碍物参数
L_cyl = 4000;    % 圆柱体长度 (mm)
R_cyl = 1000;    % 圆柱体半径 (mm) (请根据实际情况调整)
T_base = eye(4); % 基座变换矩阵
T_base(1:3, 4) = [100; 0; 0]; % 假设基座在 X=100 的位置

% 机械臂关节限制 (q1~q7), 注意 q4 是 mm
q_min = [-180,   0, -225,   50, -180, -180, -180];
q_max = [ 180,  180,  45, 1400,  180,  180,  180];

%% ========== 2. 设置起点与目标点 ==========
% 初始关节角度 [度/mm]
th1=0; th2=0; th3=0; th4=300; th5=0; th6=0; th7=0;
theta_init = [th1; th2; th3; th4; th5; th6; th7];

h_fig = figure('Name', '空间站机械臂工作空间仿真', 'Color', 'w', 'Position', [100, 100, 1200, 800]);
ax = axes('Parent', h_fig);
hold(ax, 'on');
grid(ax, 'on');


obstacles = generate_obstacles(true, ax, L, R, 10);

% 定义 2000mm 立方体工作空间的边界 (单位: mm)
x_min = -1000; x_max = 1000; 
y_min = -1000; y_max = 1000;
z_min = 0;     z_max = 2000; 

% 随机生成在立方体内的目标点 (3x1 列向量)
target_pos = [
    x_min + (x_max - x_min) * rand();
    y_min + (y_max - y_min) * rand();
    z_min + (z_max - z_min) * rand()
];

% 打印出来看看生成的点在哪里
fprintf('随机生成的目标末端位置: X=%.1f, Y=%.1f, Z=%.1f [mm]\n', target_pos(1), target_pos(2), target_pos(3));
% target_pos = [-300; -400; 1500];     % 目标末端位置 [mm]
target_R = eye(3);              

fprintf('初始关节角度: [%d, %d, %d, %d, %d, %d, %d]\n', th1, th2, th3, th4, th5, th6, th7);
fprintf('目标位置: [%.1f, %.1f, %.1f]\n', target_pos(1), target_pos(2), target_pos(3));

%% ========== 3. 调用逆运动学 (IK) 求解目标姿态 ==========
fprintf('\n开始求解逆运动学...\n');
[theta_result, success, error_hist] = InverseKinematics_Numerical(...
    target_pos, target_R, theta_init, ...
    20000, [0.5, 0.01], 0.2);

if ~success
    fprintf('\n[警告] IK 求解未收敛！目标点可能不可达。测试终止。\n');
    return;
end

fprintf('========== IK 求解成功 ==========\n');
fprintf('目标关节角度:\n  [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n', theta_result);

%rrt
q_start = theta_init';   % 转换为 1x7 行向量
q_goal = theta_result';  % 转换为 1x7 行向量

fprintf('\n开始 RRT 路径规划\n');
path = RRT_JointSpace(q_start, q_goal, q_min, q_max,obstacles);

if isempty(path)
    fprintf('\n[错误] RRT 规划失败！\n');
    return;
end

%% ========== 5. 动画可视化 ==========


fprintf('\n开始轨迹优化...\n');
T_total = 10;        % 期望运行 10 秒
control_freq = 50;   % 50 Hz 控制频率 (生成 500 个平滑点)
show_plot = true;    % 开启图表显示

% 调用刚写好的函数
[smooth_path, smooth_vel, smooth_acc, time_fine] = SmoothTrajectory_Spline(path, T_total, control_freq,show_plot);

fprintf('轨迹优化完成！从 %d 个 RRT 折点，生成了 %d 个平滑控制点。\n', size(path,1), size(smooth_path,1));


%% ========== 6. 动画可视化 (使用平滑轨迹) ==========
% fprintf('\n开始动画演示...\n');
% figure('Color', 'white', 'Position', [100, 100, 1000, 800]);
% ax = gca;
% hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
% axis(ax, [-2000, 2000, -2000, 2000, -500, 2500]); 
% view(ax, 134, 12);
% xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
% title('丝滑版：逆解 + RRT + 样条优化 轨迹演示');
% 
% plot3(target_pos(1), target_pos(2), target_pos(3), 'r*', 'MarkerSize', 15, 'LineWidth', 2);
% text(target_pos(1), target_pos(2), target_pos(3)+200, 'Target', 'Color', 'r', 'FontWeight', 'bold');
% 
% num_smooth_points = size(smooth_path, 1);
% trajectory = zeros(3, num_smooth_points);
% 
% % 为了防止动画播放太慢，我们每隔几个点刷新一次画面 (抽样显示)
% display_step = 5; 
% 
% for step = 1 : display_step : num_smooth_points
%     q_current = smooth_path(step, :);
% 
%     cla(ax); 
%     axis(ax, [-2000, 2000, -2000, 2000, -500, 2500]); 
%     plot3(target_pos(1), target_pos(2), target_pos(3), 'r*', 'MarkerSize', 15, 'LineWidth', 2);
% 
%     % 调用你的正解与绘图函数
%     DHfk7Dof_Lnya(q_current(1), q_current(2), q_current(3), q_current(4), ...
%                   q_current(5), q_current(6), q_current(7), 0);
% 
%     % 提取当前末端位置并画轨迹线
%     current_pos = Link(8).p(1:3); 
%     trajectory(:, step) = current_pos;
% 
%     % 绘制目前走过的轨迹
%     valid_idx = 1:step;
%     valid_idx = valid_idx(trajectory(1, valid_idx) ~= 0); % 过滤掉还没走到全是0的点
%     plot3(trajectory(1, valid_idx), trajectory(2, valid_idx), trajectory(3, valid_idx), 'b-', 'LineWidth', 2);
% 
%     title(sprintf('平滑轨迹执行中... 时间: %.2f / %.2f s', time_fine(step), T_total));
%     drawnow;
% end
% 
% fprintf('\n全流程运行完毕!\n');


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
fprintf('\n开始动画演示...\n');
figure('Color', 'white', 'Position', [100, 100, 1000, 800]);
ax = gca;
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
% 扩大显示范围以免机械臂跑出画面
axis(ax, [-2000, 2000, -2000, 2000, -500, 2500]); 
view(ax, 134, 12);
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('无障碍物纯 RRT 关节空间路径演示');

% 绘制目标点
plot3(target_pos(1), target_pos(2), target_pos(3), 'r*', 'MarkerSize', 15, 'LineWidth', 2);
text(target_pos(1), target_pos(2), target_pos(3)+200, 'Target', 'Color', 'r', 'FontWeight', 'bold');

num_waypoints = size(path, 1);
trajectory = zeros(3, num_waypoints);

% 遍历 RRT 输出的路径点并绘制
for step = 1:num_waypoints
    q_current = path(step, :);

    cla(ax); % 清除上一帧

    % 重绘静态元素
    axis(ax, [-2000, 2000, -2000, 2000, -500, 2500]); 
    plot3(target_pos(1), target_pos(2), target_pos(3), 'r*', 'MarkerSize', 15, 'LineWidth', 2);
    text(target_pos(1), target_pos(2), target_pos(3)+200, 'Target', 'Color', 'r', 'FontWeight', 'bold');

    % 调用你的正解与绘图函数绘制机械臂本体
    DHfk7Dof_Lnya(q_current(1), q_current(2), q_current(3), q_current(4), ...
                  q_current(5), q_current(6), q_current(7), 0);

    % 提取当前末端位置
    current_pos = Link(8).p(1:3); 
    trajectory(:, step) = current_pos;

    % 绘制末端留下的轨迹线
    plot3(trajectory(1, 1:step), trajectory(2, 1:step), trajectory(3, 1:step), 'b-', 'LineWidth', 1.5);

    title(sprintf('RRT 路径执行中... 进度: %d / %d', step, num_waypoints));
    drawnow;
    pause(0.02); % 稍微调快了动画速度
end

fprintf('\n动画演示完成!\n');