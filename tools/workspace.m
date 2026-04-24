function [X, Y, Z] = workspace(n, q_min, q_max, T_base, ax)

    global Link
    ToRad = pi/180;
    
    Build_7DOFRobot_Lnya;
    
    X = zeros(1, n);
    Y = zeros(1, n);
    Z = zeros(1, n);
    
    fprintf('\n开始计算工作空间 (Monte Carlo, %d 点)...\n', n);
    
    for j = 1:n
        % 根据物理限位生成随机关节角度/伸缩量
        q = q_min + (q_max - q_min) .* rand(1, 7);
        
        Link(2).th = q(1) * ToRad;
        Link(3).th = q(2) * ToRad;
        Link(4).th = q(3) * ToRad;
        Link(5).th = 0;             
        Link(6).th = q(5) * ToRad;
        Link(7).th = q(6) * ToRad;
        Link(8).th = q(7) * ToRad;
        
        Link(5).dz = q(4);          
        
        for i = 1:8
            Matrix_DH_Ln(i);
        end
        
        % 应用基座变换矩阵 T_base
        Link(1).A = T_base * Link(1).A;
        % 【关键点】手动更新 Link(1).p 确保基准点正确
        Link(1).p = Link(1).A(:,4); 
        
        % 计算正运动学累积变换
        for i = 2:8
            Link(i).A = Link(i-1).A * Link(i).A;
            Link(i).p = Link(i).A(:,4);
        end
        
        % 提取末端执行器坐标
        X(j) = Link(8).p(1);
        Y(j) = Link(8).p(2);
        Z(j) = Link(8).p(3);
        
        if mod(j, 10000) == 0
            fprintf('  进度: %d / %d\n', j, n);
        end
    end
    fprintf('计算完成!\n');
    
    %% 绘制点云
    % 将点云叠加到指定的坐标系 ax 中（即空间站环境）
    hold(ax, 'on');
    % 使用较小的点绘制，防止点数过多变成黑乎乎一团
    plot3(ax, X, Y, Z, 'b.', 'MarkerSize', 1); 
    
    fprintf('\n工作空间范围:\n');
    fprintf('X: [%.1f, %.1f] mm\n', min(X), max(X));
    fprintf('Y: [%.1f, %.1f] mm\n', min(Y), max(Y));
    fprintf('Z: [%.1f, %.1f] mm\n', min(Z), max(Z));
end