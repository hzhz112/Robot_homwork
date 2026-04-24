function T_base_final = move_base_to_target(target_id, obstacles, L, R, ax, q, current_base_x)
    % 移动基座到目标位置（不清除画布，只更新机械臂位置）

    % 1. 获取目标位置信息
    target_pos = obstacles(target_id).pos;
    target_x = target_pos(1);

    fprintf('收到抓取指令：目标 %d 号球\n', target_id);
    fprintf('  坐标: X=%.1f, Y=%.1f, Z=%.1f\n', target_pos(1), target_pos(2), target_pos(3));

    % 2. 决策逻辑
    mid_point = L / 2;
    if target_x <= mid_point
        target_base_x = 1000;
        region_str = '左半区';
    else
        target_base_x = 3000;
        region_str = '右半区';
    end
    fprintf('  决策结果：目标位于%s，底座将移至 X = %d\n', region_str, target_base_x);

    % 3. 生成平滑移动路径
    slide_positions = linspace(current_base_x, target_base_x, 25);

    % 4. 获取当前环境中的所有对象（用于区分机械臂和环境）
    pure_env_objs = get(ax, 'Children');

    % 5. 动画循环
    for idx = 1:length(slide_positions)
        this_x = slide_positions(idx);

        % 删除上一帧的机械臂
        current_objs = get(ax, 'Children');
        robot_objs = setdiff(current_objs, pure_env_objs);
        robot_objs = robot_objs(isgraphics(robot_objs));
        if ~isempty(robot_objs)
            delete(robot_objs);
        end

        % 计算基座矩阵
        T_base_current = eye(4);
        T_base_current(1:3, 4) = [this_x; 0; -R+100];

        % 绘制当前帧的机械臂
        draw_robot(q, T_base_current, ax, false);

        title(ax, sprintf('移动模式：锁定 %d 号目标 | 底座位置 X = %.1f', target_id, this_x), ...
              'FontSize', 14, 'FontWeight', 'bold');

        drawnow;
    end

    T_base_final = T_base_current;
    fprintf('  底座已就位。\n');
end