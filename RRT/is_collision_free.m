function safe = is_collision_free(q, obstacles, L, R, base_pos)
    % is_collision_free 检查当前关节角 q 对应的机械臂姿态是否安全
    safe = true;

    points = get_robot_points(q, base_pos);

    % 设置机械臂自身的物理碰撞半径 (即把它视作多粗的圆柱，单位: mm)
    arm_radius = 20; 
    
    for i = 1:size(points, 1)
        pt = points(i, :);
        px = pt(1); py = pt(2); pz = pt(3);
        
        % ==========================================
        % 检测 1：圆柱体工作空间边界
        % 圆柱长 L=4000 (X轴: 0~4000)，半径 R=1000
        % ==========================================
        % 检查 X 轴方向（注意加上机械臂半径余量防止擦边）
        if px < (0 + arm_radius) || px > (L - arm_radius)
            safe = false;
            return;
        end
        
        % 检查圆柱侧面 (Y-Z 平面)
        % 【修复】：因为滑轨在 Z = -R 处，底座及附近连杆的 Z 坐标接近 -R。
        % 为了防止误判底座撞墙，我们只对高于底座一定高度的部分进行严格的圆柱面校验。
        if pz > (-R + arm_radius + 50) 
            if (py^2 + pz^2) > (R - arm_radius)^2
                safe = false;
                return;
            end
        end
        
        % ==========================================
        % 检测 2：随机生成的球体障碍物
        % ==========================================
        if ~isempty(obstacles)
            for j = 1:length(obstacles)
                obs_pos = obstacles(j).pos; % 是一个 [3x1] 向量
                obs_r = obstacles(j).radius;
                
                % 计算采样点到球心的欧氏距离
                dist = sqrt((px - obs_pos(1))^2 + (py - obs_pos(2))^2 + (pz - obs_pos(3))^2);
                
                % 如果距离小于 (障碍物半径 + 机械臂自身半径)，说明撞上了
                if dist <= (obs_r + arm_radius)
                    safe = false;
                    return;
                end
            end
        end
    end
end

function points = get_robot_points(q, base_pos)
    % 7自由度机器人正运动学
    % q = [th1, th2, th3, th4, th5, th6, th7] (单位: 度, 度, 度, mm, 度, 度, 度)
    global Link

    % 初始化机器人DH参数
    Build_7DOFRobot_Lnya;

    ToRad = pi/180;

    % 设置关节角和移动副
    Link(2).th = q(1) * ToRad;
    Link(3).th = q(2) * ToRad;
    Link(4).th = q(3) * ToRad;
    Link(5).th = 0;
    Link(6).th = q(5) * ToRad;
    Link(7).th = q(6) * ToRad;
    Link(8).th = q(7) * ToRad;
    Link(5).dz = q(4);  % 移动副

    % 计算DH矩阵
    for i = 1:8
        Matrix_DH_Ln(i);
    end

    % 累积变换，加入基座偏移
    % 构建基座变换矩阵
    T_base = eye(4);
    T_base(1:3, 4) = base_pos;

    % 应用基座变换到Link(1)
    Link(1).A = T_base * Link(1).A;
    Link(1).p = Link(1).A(1:3, 4);
    Link(1).R = Link(1).A(1:3, 1:3);

    for i = 2:8
        Link(i).A = Link(i-1).A * Link(i).A;
        Link(i).p = Link(i).A(1:3, 4);
    end

    % 提取所有关节位置作为采样点
    points = zeros(7, 3);
    for i = 2:8
        points(i-1, :) = Link(i).p(1:3)';
    end

    % 在连杆中间插值额外的点，防止连杆中间穿模
    extra_points = [];
    for i = 2:8
        p1 = Link(i-1).p(1:3);
        p2 = Link(i).p(1:3);
        dist = norm(p2 - p1);
        if dist > 200  % 如果连杆长度超过200mm，插值中间点
            n_interp = floor(dist / 100);  % 每100mm一个点
            for k = 1:n_interp-1
                t = k / (n_interp + 1);
                p_mid = p1 + t * (p2 - p1);
                extra_points = [extra_points; p_mid'];  %#ok<AGROW>
            end
        end
    end

    points = [points; extra_points];
end