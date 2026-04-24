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
th1=0; th2=0; th3=0; th4=100; th5=0; th6=0; th7=0;
theta_init = [th1; th2; th3; th4; th5; th6; th7];

% 目标位置
target_pos = [1239.124; 285.257; 753.76];    % 目标末端位置 [mm]

% 目标姿态：绕Z轴旋转45度
theta_rot = 45 * ToRad;
target_R = [cos(theta_rot), -sin(theta_rot), 0;
            sin(theta_rot),  cos(theta_rot), 0;
            0,               0,              1];

fprintf('初始关节角度: [%d, %d, %d, %d, %d, %d, %d]\n', th1, th2, th3, th4, th5, th6, th7);
fprintf('目标位置: [%.1f, %.1f, %.1f]\n', target_pos(1), target_pos(2), target_pos(3));
fprintf('目标姿态: 绕Z轴旋转45度\n');

%% ========== 第三步：计算初始位置 ==========
Link(2).th = th1 * ToRad;
Link(3).th = th2 * ToRad;
Link(4).th = th3 * ToRad;
Link(5).dz = th4;
Link(6).th = th5 * ToRad;
Link(7).th = th6 * ToRad;
Link(8).th = th7 * ToRad;

for k = 1:8
    Matrix_DH_Ln(k);
end

for k = 2:8
    Link(k).A = Link(k-1).A * Link(k).A;
    Link(k).p = Link(k).A(1:3, 4);
end

initial_pos = Link(8).p;
fprintf('初始末端位置: [%.2f, %.2f, %.2f]\n', initial_pos(1), initial_pos(2), initial_pos(3));

%% ========== 第四步：调用逆运动学求解（带姿态） ==========
fprintf('\n开始求解逆运动学（带姿态约束）...\n');

[theta_result, success, error_hist] = InverseKinematics_Numerical(...
    target_pos, target_R, theta_init, ...
    15000, [0.5, 0.01], 0.1, true);  % true = 使用姿态约束

%% ========== 第五步：显示结果 ==========
if success
    fprintf('\n========== 求解成功 ==========\n');
    fprintf('关节角度 [度]:\n');
    fprintf('  th1=%.2f, th2=%.2f, th3=%.2f, th4=%.2f\n', theta_result(1), theta_result(2), theta_result(3), theta_result(4));
    fprintf('  th5=%.2f, th6=%.2f, th7=%.2f\n', theta_result(5), theta_result(6), theta_result(7));

    % 验证结果
    Link(2).th = theta_result(1) * ToRad;
    Link(3).th = theta_result(2) * ToRad;
    Link(4).th = theta_result(3) * ToRad;
    Link(5).dz = theta_result(4);
    Link(6).th = theta_result(5) * ToRad;
    Link(7).th = theta_result(6) * ToRad;
    Link(8).th = theta_result(7) * ToRad;

    for k = 1:8
        Matrix_DH_Ln(k);
    end
    for k = 2:8
        Link(k).A = Link(k-1).A * Link(k).A;
        Link(k).p = Link(k).A(1:3, 4);
        Link(k).R = Link(k).A(1:3, 1:3);
    end

    final_pos = Link(8).p(1:3);
    final_R = Link(8).R;

    fprintf('\n验证结果:\n');
    fprintf('  末端位置: [%.2f, %.2f, %.2f]\n', final_pos(1), final_pos(2), final_pos(3));
    fprintf('  目标位置: [%.2f, %.2f, %.2f]\n', target_pos(1), target_pos(2), target_pos(3));
    fprintf('  位置误差: %.3f mm\n', norm(target_pos - final_pos));

    % 计算姿态误差
    R_err = target_R * final_R';
    theta_err = acos(max(-1, min(1, (trace(R_err) - 1) / 2)));
    fprintf('  姿态误差: %.3f 度\n', theta_err * 180 / pi);
    fprintf('==============================\n');

    %% ========== 第六步：动画可视化 ==========
    figure('Color', 'white', 'Position', [100, 100, 1200, 800]);
    axis equal;
    axis([-500, 1500, -500, 1500, -500, 1500]);
    grid on;
    view(134, 12);
    xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
    title('逆运动学动画 - 7DOF机器人（带姿态约束）');
    hold on;

    % 绘制目标点
    plot3(target_pos(1), target_pos(2), target_pos(3), 'r*', 'MarkerSize', 20, 'LineWidth', 2);
    text(target_pos(1), target_pos(2), target_pos(3)+80, 'Target', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'r');

    % 绘制初始位置
    plot3(initial_pos(1), initial_pos(2), initial_pos(3), 'g^', 'MarkerSize', 15, 'MarkerFaceColor', 'g');
    text(initial_pos(1), initial_pos(2), initial_pos(3)+80, 'Start', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'g');

    theta_animate = theta_init;
    num_steps = 100;
    theta_diff = theta_result - theta_init;
    trajectory = zeros(3, num_steps);

    fprintf('\n开始动画演示...\n');
    for step = 1:num_steps
        cla;
        axis equal;
        axis([-500, 1500, -500, 1500, -500, 1500]);
        grid on;
        view(134, 12);

        plot3(target_pos(1), target_pos(2), target_pos(3), 'r*', 'MarkerSize', 20, 'LineWidth', 2);
        plot3(initial_pos(1), initial_pos(2), initial_pos(3), 'g^', 'MarkerSize', 15, 'MarkerFaceColor', 'g');

        t = step / num_steps;
        theta_animate = theta_init + theta_diff * t;

        DHfk7Dof_Lnya(theta_animate(1), theta_animate(2), theta_animate(3), theta_animate(4), ...
                      theta_animate(5), theta_animate(6), theta_animate(7), 0);

        current_pos = Link(8).p(1:3);
        trajectory(:, step) = current_pos;

        plot3(trajectory(1, 1:step), trajectory(2, 1:step), trajectory(3, 1:step), 'b-', 'LineWidth', 1.5);
        plot3(current_pos(1), current_pos(2), current_pos(3), 'ko', 'MarkerSize', 5);

        pos_err = norm(target_pos(:) - current_pos(:));
        title(sprintf('逆运动学动画 - 进度: %d%%, 位置误差: %.2f mm', round(t*100), pos_err));

        drawnow;
        pause(0.02);
    end

    final_pos_plot = Link(8).p;
    plot3(final_pos_plot(1), final_pos_plot(2), final_pos_plot(3), 'go', 'MarkerSize', 15, 'MarkerFaceColor', 'g', 'LineWidth', 2);
    text(final_pos_plot(1), final_pos_plot(2), final_pos_plot(3)+80, 'Final', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'g');

    fprintf('\n动画演示完成!\n');

else
    fprintf('\n求解未收敛，请尝试：\n');
    fprintf('  1. 调整初始角度\n');
    fprintf('  2. 增大 max_iter\n');
    fprintf('  3. 增大步长 alpha\n');
    fprintf('  4. 确认目标位置在可达范围内\n');
    fprintf('  5. 确认目标姿态可达\n');
end