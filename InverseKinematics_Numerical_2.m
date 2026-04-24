function [theta_out, success, error_hist, iter_used] = InverseKinematics_Numerical_2(target_pos, target_R, theta_init, max_iter, tolerance, alpha, use_orientation)
%% 参数设置
if nargin < 7
    use_orientation = false;  % 默认只考虑位置
end
if nargin < 5
    tolerance = 1.0;  % 位置容差 mm
end
if nargin < 4
    max_iter = 1000;
end
if nargin < 6
    alpha = 0.5;  % 步长因子
end

ToDeg = 180/pi;
ToRad = pi/180;

%% 全局变量
global Link

%% 初始化
theta = theta_init(:);
error_hist = zeros(max_iter, 1);
success = 0;
iter_used = 0;

%% ========== 目标可达性预检 ==========
% 简单检查：目标距离是否可能在工作空间内
% 这台7DOF机械臂最大伸展约 800+800=1600mm
max_reach = 1600;
target_dist = norm(target_pos);
if target_dist > max_reach
    warning('目标位置 [%.1f, %.1f, %.1f] (距离=%.1fmm) 可能超出工作空间 (最大%.1fmm)', ...
            target_pos(1), target_pos(2), target_pos(3), target_dist, max_reach);
end

%% 迭代求解 (使用阻尼最小二乘法 DLS)
lambda_dls = 0.1;  % 基础阻尼因子

for iter = 1:max_iter
    iter_used = iter;
    
    % 更新关节角度到Link结构体 (注意：theta存储的是角度，计算时转为弧度)
    Link(2).th = theta(1) * ToRad;    % 关节1
    Link(3).th = theta(2) * ToRad;    % 关节2
    Link(4).th = theta(3) * ToRad;    % 关节3
    Link(5).dz = theta(4);            % 关节4: 移动副 (mm)
    Link(6).th = theta(5) * ToRad;    % 关节5
    Link(7).th = theta(6) * ToRad;    % 关节6
    Link(8).th = theta(7) * ToRad;    % 关节7
    
    % 计算正运动学
    for k = 1:8
        Matrix_DH_Ln(k);
    end
    for k = 2:8
        Link(k).A = Link(k-1).A * Link(k).A;
        Link(k).p = Link(k).A(1:3, 4);
    end
    
    % 当前末端位置和姿态
    current_pos = Link(8).p(1:3);  % 当前位置
    current_R = Link(8).R(1:3, 1:3);  % 当前姿态矩阵
    
    % 计算位置误差
    pos_error = target_pos - current_pos;
    pos_error_norm = norm(pos_error);
    
    % 计算姿态误差（使用轴角表示）
    if use_orientation
        R_error = target_R * current_R';  % 姿态误差矩阵
        % 从旋转矩阵提取轴角
        theta_angle = acos(max(-1, min(1, (trace(R_error) - 1) / 2)));
        if abs(theta_angle) < 1e-6
            ori_error = zeros(3, 1);
        else
            % 旋转轴
            w = [R_error(3,2) - R_error(2,3);
                 R_error(1,3) - R_error(3,1);
                 R_error(2,1) - R_error(1,2)] / (2 * sin(theta_angle));
            ori_error = theta_angle * w;
        end
        ori_error_norm = norm(ori_error);
    end
    
    % 记录误差历史
    if use_orientation
        error_hist(iter) = sqrt(pos_error_norm^2 + ori_error_norm^2); 
    else
        error_hist(iter) = pos_error_norm;
    end
    
    % 检查收敛
    pos_tol = tolerance(1);  % 取第一个元素作为位置容差
    if use_orientation
        if pos_error_norm < pos_tol && ori_error_norm < 5 * ToRad  % 位置达标且姿态误差小于5度
            success = 1;
            error_hist = error_hist(1:iter);
            break;
        end
    else
        if pos_error_norm < pos_tol
            success = 1;
            error_hist = error_hist(1:iter);
            break;
        end
    end
    
    % ==========================================================
    % 核心修正区：雅可比计算与 DLS 求解
    % ==========================================================
    
    % 1. 计算雅可比矩阵 (传入函数的旋转关节必须是弧度！)
    J = Jacobian7DoF_Ln(theta(1)*ToRad, theta(2)*ToRad, theta(3)*ToRad, theta(4), ...
                        theta(5)*ToRad, theta(6)*ToRad, theta(7)*ToRad);
                        
    if use_orientation
        % 引入姿态权重（平衡 mm 和 rad 的量级差距）
        ori_weight = 500;  % 将弧度误差"放大"到与毫米位置误差近似的量级
        W_e = diag([1, 1, 1, ori_weight, ori_weight, ori_weight]); 
        
        error = [pos_error; ori_error];
        error_weighted = W_e * error;
        J_weighted = W_e * J;
        
        % 分别设置位置和姿态的阻尼因子
        lambda_pos = 0.1;
        lambda_ori = 0.05;
        W_damp = diag([lambda_pos, lambda_pos, lambda_pos, lambda_ori, lambda_ori, lambda_ori].^2);
        
        % 使用加权后的数据计算 DLS 伪逆
        Jpseudo = J_weighted' / (J_weighted * J_weighted' + W_damp);
        delta_theta = alpha * Jpseudo * error_weighted;
    else
        J_used = J(1:3, :);  % 只用位置雅可比
        error = pos_error;
        % 常规 3x7 DLS 伪逆
        Jpseudo = J_used' / (J_used * J_used' + lambda_dls^2 * eye(3));
        delta_theta = alpha * Jpseudo * error;
    end
    
    % 2. 单位转换与步长限幅
    % 雅可比求出的 delta_theta 旋转关节单位是[弧度]，移动副(关节4)是[毫米]
    delta_theta_deg = delta_theta;
    delta_theta_deg([1:3, 5:7]) = delta_theta([1:3, 5:7]) * ToDeg; % 弧度转角度
    
    % 限制旋转关节的单次更新步长（防止因奇异点附近突变导致的发散）
    max_step_deg = 15; % 最大单次转动15度
    for i = [1:3, 5:7]
        if abs(delta_theta_deg(i)) > max_step_deg
            delta_theta_deg(i) = sign(delta_theta_deg(i)) * max_step_deg;
        end
    end
    
    % 限制移动关节的单次更新步长
    max_step_mm = 50; % 最大单次移动50mm
    if abs(delta_theta_deg(4)) > max_step_mm
        delta_theta_deg(4) = sign(delta_theta_deg(4)) * max_step_mm;
    end

    % 3. 更新关节角度
    theta = theta + delta_theta_deg;
    
    % 4. 关节限幅保护
    theta(1:3) = max(min(theta(1:3), 180), -180);    % 关节1-3: ±180度
    theta(4)   = max(min(theta(4), 1400), 50);       % 关节4: 移动副 50-1400mm
    theta(5:7) = max(min(theta(5:7), 180), -180);    % 关节5-7: ±180度
    
    % ==========================================================
    
    % 检测奇异或发散
    if pos_error_norm > 5000
        warning('位置误差过大 (%.1fmm)，可能已发散或目标不可达', pos_error_norm);
        break;
    end
end

%% 转换输出
theta_out = theta;
% theta_out(1:3) 和 (5:7) 是度，theta_out(4) 是mm

%% 结果报告
if success
    if use_orientation
        fprintf('逆运动学求解成功! 迭代次数: %d, 位置误差: %.3f mm, 姿态误差: %.3f 度\n', ...
                iter_used, pos_error_norm, ori_error_norm * ToDeg);
    else
        fprintf('逆运动学求解成功! 迭代次数: %d, 最终误差: %.3f mm\n', iter_used, error_hist(end));
    end
else
    fprintf('逆运动学未收敛! 迭代次数: %d, 最终误差: %.3f mm\n', iter_used, error_hist(end));
end

end