close all;
clear;
clc;
global Link
ToDeg = 180/pi;
ToRad = pi/180;

%% ========== 第一步：初始化机器人 ==========
fprintf('初始化机器人...\n');
Build_7DOFRobot_Lnya;

%% ========== 第二步：设置参数 ==========
% 初始关节角度 [度]
th1=0; th2=90; th3=-90; th4=300; th5=90; th6=0; th7=0;
theta_init = [th1; th2; th3; th4; th5; th6; th7];

% 目标位置和姿态
target_pos = [-300; -400; 1500];    % 目标末端位置 [mm]
% target_R = eye(3);              % 目标姿态 (单位阵 = 无旋转)


theta = deg2rad(30);  % 将 30 度转换为弧度
target_R = [1, 0,          0;
            0, cos(theta), -sin(theta);
            0, sin(theta),  cos(theta)];

fprintf('初始关节角度: [%d, %d, %d, %d, %d, %d, %d]\n', th1, th2, th3, th4, th5, th6, th7);
fprintf('目标位置: [%.1f, %.1f, %.1f]\n', target_pos(1), target_pos(2), target_pos(3));

%% ========== 第三步：计算初始位置 ==========
% 先计算正运动学获取初始末端位置
Link(2).th = th1 * ToRad;
Link(3).th = th2 * ToRad;
Link(4).th = th3 * ToRad;
Link(5).dz = th4;        % 移动副
Link(6).th = th5 * ToRad;
Link(7).th = th6 * ToRad;
Link(8).th = th7 * ToRad;

% 计算 DH 矩阵并累积变换
for k = 1:8
    Matrix_DH_Ln(k);  % 计算 Link(k).A (单个链接的变换矩阵)
end

% 累积变换：从 Link(1) 到 Link(8)
for k = 2:8
    Link(k).A = Link(k-1).A * Link(k).A;
    Link(k).p = Link(k).A(1:3, 4);
end

initial_pos = Link(8).p;
fprintf('初始末端位置: [%.2f, %.2f, %.2f]\n', initial_pos(1), initial_pos(2), initial_pos(3));

%% ========== 第四步：调用逆运动学求解 ==========
fprintf('\n开始求解逆运动学...\n');

[theta_result, success, error_hist] = InverseKinematics_Numerical(...
    target_pos, target_R, theta_init, ...
    20000, [0.5, 0.01], 0.2,true);

%% ========== 第五步：显示结果 ==========
if success
    fprintf('\n========== 求解成功 ==========\n');
    fprintf('关节角度 [度]:\n');
    fprintf('  th1=%.2f, th2=%.2f, th3=%.2f, th4=%.2f\n', theta_result(1), theta_result(2), theta_result(3), theta_result(4));
    fprintf('  th5=%.2f, th6=%.2f, th7=%.2f\n', theta_result(5), theta_result(6), theta_result(7));
    fprintf('==============================\n');

    %% ========== 第六步：动画可视化 ==========
    % 创建新的图形窗口
    figure('Color', 'white', 'Position', [100, 100, 1200, 800]);
    axis equal;
    axis([-500, 1500, -500, 1500, -500, 1500]);
    grid on;
    view(134, 12);
    xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
    title('逆运动学动画 - 7DOF机器人可视化');
    hold on;

    % 绘制目标点 (红色星号)
    plot3(target_pos(1), target_pos(2), target_pos(3), 'r*', 'MarkerSize', 20, 'LineWidth', 2);
    text(target_pos(1), target_pos(2), target_pos(3)+80, 'Target', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'r');

    % 绘制初始位置 (绿色三角形)
    plot3(initial_pos(1), initial_pos(2), initial_pos(3), 'g^', 'MarkerSize', 15, 'MarkerFaceColor', 'g');
    text(initial_pos(1), initial_pos(2), initial_pos(3)+80, 'Start', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'g');

    % 设置初始角度
    theta_animate = theta_init;

    % 动画：从初始角度逐渐变化到最终角度
    num_steps = 50;  % 动画步数
    theta_diff = theta_result - theta_init;

    % 初始化轨迹存储
    trajectory = zeros(3, num_steps);

    fprintf('\n开始动画演示...\n');
    for step = 1:num_steps
        cla;  % 清除当前图形

        % 重新绘制坐标系和目标点
        axis equal;
        axis([-500, 1500, -500, 1500, -500, 1500]);
        grid on;
        view(134, 12);

        % 绘制目标点
        plot3(target_pos(1), target_pos(2), target_pos(3), 'r*', 'MarkerSize', 20, 'LineWidth', 2);
        text(target_pos(1), target_pos(2), target_pos(3)+80, 'Target', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'r');

        % 绘制初始位置
        plot3(initial_pos(1), initial_pos(2), initial_pos(3), 'g^', 'MarkerSize', 15, 'MarkerFaceColor', 'g');
        text(initial_pos(1), initial_pos(2), initial_pos(3)+80, 'Start', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'g');

        % 插值计算当前角度
        t = step / num_steps;
        theta_animate = theta_init + theta_diff * t;

        % 使用 DHfk7Dof_Lnya 绘制机器人当前位置
        DHfk7Dof_Lnya(theta_animate(1), theta_animate(2), theta_animate(3), theta_animate(4), ...
                      theta_animate(5), theta_animate(6), theta_animate(7), 0);

        % 获取当前末端位置
        current_pos = Link(8).p(1:3);  % 只取前3个元素（去掉齐次坐标1）

        % 存储轨迹
        trajectory(:, step) = current_pos;

        % 绘制运动轨迹
        plot3(trajectory(1, 1:step), trajectory(2, 1:step), trajectory(3, 1:step), 'b-', 'LineWidth', 1.5);
        plot3(current_pos(1), current_pos(2), current_pos(3), 'ko', 'MarkerSize', 5);

        % 计算误差
        pos_err = norm(target_pos(:) - current_pos(:));

        % 显示当前进度
        title(sprintf('逆运动学动画 - 进度: %d%%, 位置误差: %.2f mm', ...
                      round(t*100), pos_err));

        drawnow;
        pause(0.005);  % 控制动画速度
    end

    % 最终标记
    final_pos = Link(8).p;
    plot3(final_pos(1), final_pos(2), final_pos(3), 'go', 'MarkerSize', 15, 'MarkerFaceColor', 'g', 'LineWidth', 2);
    text(final_pos(1), final_pos(2), final_pos(3)+80, 'Final', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'g');

    fprintf('\n动画演示完成!\n');
    fprintf('最终末端位置: [%.2f, %.2f, %.2f]\n', final_pos(1), final_pos(2), final_pos(3));
    fprintf('目标位置:     [%.2f, %.2f, %.2f]\n', target_pos(1), target_pos(2), target_pos(3));
    % fprintf('位置误差: %.3f mm\n', norm(target_pos - final_pos));

else
    fprintf('\n求解未收敛，请尝试：\n');
    fprintf('  1. 调整初始角度\n');
    fprintf('  2. 增大 max_iter\n');
    fprintf('  3. 增大步长 alpha\n');
    fprintf('  4. 确认目标位置在可达范围内\n');
end
