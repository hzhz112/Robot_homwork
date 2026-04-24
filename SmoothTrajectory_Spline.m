function [smooth_path, smooth_vel, smooth_acc, time_fine] = SmoothTrajectory_Spline(path, T_total, control_freq, show_plot)
    % SmoothTrajectory_434: 纯正工业级 4-3...3-4 轨迹规划器
    % 特性: 严格保证起点和终点的 速度(v=0) 且 加速度(a=0)，实现零冲击平滑起停。
    % 
    % 输入:
    %   path         - N x D 矩阵 (N个途径点, D个自由度)
    %   T_total      - 期望运行的总时间 (秒)
    %   control_freq - 控制下发频率 (Hz)
    
    if nargin < 4, show_plot = false; end

    N = size(path, 1);
    dim = size(path, 2);

    %% 1. 基于弦长分配每段的时间 (Time Parameterization)
    dist_array = zeros(N-1, 1);
    for i = 1:N-1
        dist_array(i) = norm(path(i+1,:) - path(i,:));
    end
    
    % 归一化并分配真实时间 h
    if sum(dist_array) == 0
        h = ones(N-1, 1) * (T_total / (N-1));
    else
        h = (dist_array / sum(dist_array)) * T_total;
    end
    
    %% 2. 构建三对角矩阵系统 A * V = B 求解途经点速度
    % A 矩阵大小为 (N-2) x (N-2)
    % B 矩阵大小为 (N-2) x dim
    if N >= 3
        A = zeros(N-2, N-2);
        B = zeros(N-2, dim);
        
        for i = 2 : N-1
            k = i - 1; % 矩阵的行号
            if i == 2
                if N == 3 % 只有两段(4-4)
                    A(k, k) = 6/h(1) + 6/h(2);
                    B(k, :) = 12*(path(2,:) - path(1,:))/h(1)^2 + 12*(path(3,:) - path(2,:))/h(2)^2;
                else
                    A(k, k)   = 6/h(1) + 4/h(2);
                    A(k, k+1) = 2/h(2);
                    B(k, :)   = 12*(path(2,:) - path(1,:))/h(1)^2 + 6*(path(3,:) - path(2,:))/h(2)^2;
                end
            elseif i == N-1
                A(k, k-1) = 2/h(i-1);
                A(k, k)   = 4/h(i-1) + 6/h(i);
                B(k, :)   = 6*(path(i,:) - path(i-1,:))/h(i-1)^2 + 12*(path(i+1,:) - path(i,:))/h(i)^2;
            else
                A(k, k-1) = 2/h(i-1);
                A(k, k)   = 4/h(i-1) + 4/h(i);
                A(k, k+1) = 2/h(i);
                B(k, :)   = 6*(path(i,:) - path(i-1,:))/h(i-1)^2 + 6*(path(i+1,:) - path(i,:))/h(i)^2;
            end
        end
        
        % 求解内部节点的速度 V
        V_inner = A \ B; 
        V = [zeros(1, dim); V_inner; zeros(1, dim)]; % 首尾速度强制为0
    else
        % 如果只有2个点，退化为两点间的单段规划 (直接用V=0即可)
        V = zeros(2, dim);
    end

    %% 3. 分段生成密集轨迹点
    time_fine = []; smooth_path = []; smooth_vel = []; smooth_acc = [];
    t_current = 0;

    for i = 1 : N-1
        % 计算该段需要生成的点数
        if i == N-1
            num_pts = max(2, round(control_freq * h(i))); 
            t_seg = linspace(0, h(i), num_pts)';
        else
            num_pts = max(2, round(control_freq * h(i)));
            t_seg = linspace(0, h(i), num_pts+1)';
            t_seg(end) = []; % 剔除最后一点防重复
            num_pts = length(t_seg);
        end
        
        q_seg = zeros(num_pts, dim); v_seg = zeros(num_pts, dim); a_seg = zeros(num_pts, dim);
        dq = path(i+1,:) - path(i,:);
        
        % [核心]: 4次-3次-4次 多项式计算
        if i == 1 && N >= 3 
            % 第一段：4次多项式
            for d = 1:dim
                c3 = (4*dq(d) - V(2,d)*h(1)) / h(1)^3;
                c4 = (V(2,d)*h(1) - 3*dq(d)) / h(1)^4;
                q_seg(:,d) = path(1,d) + c3*t_seg.^3 + c4*t_seg.^4;
                v_seg(:,d) = 3*c3*t_seg.^2 + 4*c4*t_seg.^3;
                a_seg(:,d) = 6*c3*t_seg + 12*c4*t_seg.^2;
            end
        elseif i == N-1 && N >= 3
            % 最后一段：4次多项式
            for d = 1:dim
                c0 = path(i,d);
                c1 = V(i,d);
                c3 = (3*V(i,d)*h(i) - 8*dq(d)) / h(i)^3;
                c4 = (3*dq(d) - V(i,d)*h(i)) / h(i)^4;
                c2 = -3*c3*h(i) - 6*c4*h(i)^2;
                
                q_seg(:,d) = c0 + c1*t_seg + c2*t_seg.^2 + c3*t_seg.^3 + c4*t_seg.^4;
                v_seg(:,d) = c1 + 2*c2*t_seg + 3*c3*t_seg.^2 + 4*c4*t_seg.^3;
                a_seg(:,d) = 2*c2 + 6*c3*t_seg + 12*c4*t_seg.^2;
            end
        else
            % 中间段：3次多项式
            for d = 1:dim
                a0 = path(i,d);
                a1 = V(i,d);
                a2 = 3*dq(d)/h(i)^2 - (2*V(i,d) + V(i+1,d))/h(i);
                a3 = 2*(-dq(d))/h(i)^3 + (V(i,d) + V(i+1,d))/h(i)^2;
                
                q_seg(:,d) = a0 + a1*t_seg + a2*t_seg.^2 + a3*t_seg.^3;
                v_seg(:,d) = a1 + 2*a2*t_seg + 3*a3*t_seg.^2;
                a_seg(:,d) = 2*a2 + 6*a3*t_seg;
            end
        end
        
        % 拼接到全局序列
        time_fine = [time_fine; t_current + t_seg]; %#ok<AGROW>
        smooth_path = [smooth_path; q_seg];         %#ok<AGROW>
        smooth_vel = [smooth_vel; v_seg];           %#ok<AGROW>
        smooth_acc = [smooth_acc; a_seg];           %#ok<AGROW>
        
        t_current = t_current + h(i);
    end

    %% 4. 可选：绘制分析图表
    if show_plot
        figure('Name', '4-3-4 轨迹优化分析', 'Color', 'white', 'Position', [150, 150, 1000, 800]);
        joints_to_plot = [1, min(4, dim)]; 
        titles = {sprintf('关节 %d', joints_to_plot(1)), sprintf('伸缩关节 %d', joints_to_plot(2))};
        for j = 1:length(joints_to_plot)
            joint_idx = joints_to_plot(j);
            % 位置
            subplot(3, 2, j); hold on; grid on;
            plot(cumsum([0; h]), path(:, joint_idx), 'ro', 'LineWidth', 1.5, 'MarkerSize', 6);
            plot(time_fine, smooth_path(:, joint_idx), 'b-', 'LineWidth', 2);
            title([titles{j}, ' - 位置']); xlabel('时间 (s)'); 
            if j == 1, legend('RRT途径点', '4-3-4平滑曲线', 'Location', 'best'); end
            % 速度
            subplot(3, 2, j + 2); grid on; hold on;
            plot(time_fine, smooth_vel(:, joint_idx), 'g-', 'LineWidth', 2);
            title([titles{j}, ' - 速度 (首尾为0)']); xlabel('时间 (s)'); 
            % 加速度
            subplot(3, 2, j + 4); grid on; hold on;
            plot(time_fine, smooth_acc(:, joint_idx), 'm-', 'LineWidth', 2);
            title([titles{j}, ' - 加速度 (首尾必须为0!)']); xlabel('时间 (s)'); 
        end
    end
end