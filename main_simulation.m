clear; clc; close all;

%% ========== 添加路径 ==========
addpath('visualization');
addpath('tools');
addpath('RRT\');

%% ========== 加载配置 ==========
config;
ENABLE_WORKSPACE_CLOUD  = false;  %true
num_obstacles = 2; %球的数量

%% ========== 初始化图形窗口 ==========
h_fig = figure('Name', '空间站机械臂工作空间仿真', 'Color', 'w', 'Position', [100, 100, 1200, 800]);
ax = axes('Parent', h_fig);
hold(ax, 'on');
grid(ax, 'on');

axis(ax, 'equal');
xlabel(ax, 'X 轴 (mm)');
ylabel(ax, 'Y 轴 (mm)');
zlabel(ax, 'Z 轴 (mm)');
view(ax, 45, 25);

draw_workspace(L, R, ax);

%% ========== 生成球体 ==========
[obstacles, ball_handles, text_handles] = generate_obstacles(true, ax, L, R, num_obstacles);
h_env_static = get(ax, 'Children');
%% ========== 初始关节变量 ==========
q_initial = [0, 90, -90, 400, 90, 0, 0];  % 初始姿态
q = q_initial;  % 当前姿态

fprintf('\n========== 开始按顺序抓取任务 ==========\n');
fprintf('初始关节角度: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]\n', q);

% 初始底座位置
current_x = 2000;
h_robot_parts = [];
%% ========== 依次抓取 1~10 号球 ==========
for target_id = 1:num_obstacles
    fprintf('\n----- 开始抓取 %d 号球 -----\n', target_id);

    % 每次抓取前重置为初始姿态
    q = q_initial;

    if ~isempty(h_robot_parts)
        valid_handles = h_robot_parts(isgraphics(h_robot_parts));
        if ~isempty(valid_handles)
            delete(valid_handles);
        end
        h_robot_parts = []; % 彻底清空句柄记录
    end

    % 移动基座
    T_base = move_base_to_target(target_id, obstacles, L, R, ax, q, current_x);
    current_x = T_base(1, 4);

    h_robot_parts = setdiff(get(ax, 'Children'), h_env_static);

    % 获取目标位置
    target_pos = obstacles(target_id).pos;
    P_world = [target_pos(:); 1];
    P_local = inv(T_base) * P_world;
    target_pos_local = P_local(1:3);

    fprintf('  世界坐标: X=%.1f, Y=%.1f, Z=%.1f\n', target_pos(1), target_pos(2), target_pos(3));

    vec_to_target = target_pos_local(1:2);
    ideal_yaw_rad = atan2(vec_to_target(2), vec_to_target(1));

    % 将 1 轴的初始猜测值强制对准目标 (注意弧度转角度)
    q(1) = rad2deg(ideal_yaw_rad);
    % 逆运动学求解
    theta_init = q';
    target_R = eye(3);

    [theta_result, success, error_hist] = InverseKinematics_Numerical(...
        target_pos_local, target_R, theta_init, ...
        20000, [0.5, 0.01], 0.2);

    if success
        fprintf('  [IK 求解成功] 关节角度: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n', theta_result);

        q_start = q;
        q_goal = theta_result';

        fprintf('  开始 RRT 路径规划...\n');
        base_pos = T_base(1:3, 4);

        path = RRT_JointSpace(q_start, q_goal, q_min, q_max, obstacles, base_pos);

        if ~isempty(path)
            fprintf('  [RRT 规划成功] 共 %d 个路径点，执行动画...\n', size(path, 1));

            % 确保在正确的 figure 和 axes 上绘制
            set(0, 'CurrentFigure', h_fig);
            axes(ax);

            for i = 1:size(path, 1)
                q_current = path(i, :);

                % 删除上一帧机械臂
                if ~isempty(h_robot_parts)
                    valid_handles = h_robot_parts(isgraphics(h_robot_parts));
                    if ~isempty(valid_handles)
                        delete(valid_handles);
                    end
                end

                objs_before = get(ax, 'Children');
                % 确保在正确的画布上绘制
                figure(h_fig);
                axes(ax);
                draw_robot(q_current, T_base, ax, false);
                objs_after = get(ax, 'Children');
                h_robot_parts = setdiff(objs_after, objs_before);

                title(ax, sprintf('抓取进度: %d / %d (当前: %d号球)', i, size(path, 1), target_id), 'FontSize', 14);
                drawnow;
                pause(0.02);
            end

            fprintf('  [%d号球抓取成功!]\n', target_id);

            % 删除被抓取的球和编号
            if isgraphics(ball_handles(target_id))
                delete(ball_handles(target_id));
                ball_handles(target_id) = gobjects(1);
            end
            if isgraphics(text_handles(target_id))
                delete(text_handles(target_id));
                text_handles(target_id) = gobjects(1);
            end
            
            fprintf('  机械臂回到初始姿态...\n');
            
            % 1. 清除当前（抓取完成状态）的机械臂
            if ~isempty(h_robot_parts)
                valid_handles = h_robot_parts(isgraphics(h_robot_parts));
                if ~isempty(valid_handles)
                    delete(valid_handles);
                end
            end
            
            % 2. 画出瞬间重置后的机械臂，并严格接管新句柄
            objs_before = get(ax, 'Children');
            draw_robot(q_initial, T_base, ax, false);  % 直接用 q_initial 画
            objs_after = get(ax, 'Children');
            h_robot_parts = setdiff(objs_after, objs_before);

            q = q_initial;  % 重置为初始姿态

        else
            fprintf('  [RRT 规划失败] 无法到达 %d号球\n', target_id);
        end
    else
        fprintf('  [IK 求解失败] %d号球不可达\n', target_id);
    end
end

fprintf('\n========== 全部抓取任务完成! ==========\n');

%% ========== [可选调试] 计算工作空间点云 ==========
if ENABLE_WORKSPACE_CLOUD
    fprintf('\n[调试开启] 正在计算蒙特卡洛工作空间...\n');
    n_points = 80000; 
    workspace(n_points, q_min, q_max, T_base, ax);
else
    fprintf('\n[调试关闭] 已跳过蒙特卡洛工作空间计算。\n');
end



%% ========== 图形设置 ==========

xlim(ax, [-R-500, L+R+500]);
ylim(ax, [-R-500, R+500]);
zlim(ax, [-R-500, R+500]);
title(ax, '空间站机械臂工作空间仿真 - 任务完成', 'FontSize', 14, 'FontWeight', 'bold');
fprintf('\n仿真完成!\n');