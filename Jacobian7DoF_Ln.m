function J=Jacobian7DoF_Ln(th1,th2,th3,th4,th5,th6,th7)
% 7自由度机械臂几何雅可比矩阵
% 关节配置: 关节1,2,3,5,6,7是旋转副，关节4是移动副(沿Z轴移动)
%
% 输入: 各关节角度 [度] (注意: th4是移动副，单位是mm)
% 输出: 6x7 雅可比矩阵 (前3行线速度，后3行角速度)

global Link

jsize = 7;
J = zeros(6, jsize);

% 设置关节角度
Link(2).th = th1 * pi / 180;  % 关节1: 旋转副
Link(3).th = th2 * pi / 180;  % 关节2: 旋转副
Link(4).th = th3 * pi / 180;  % 关节3: 旋转副
Link(5).dz = th4;              % 关节4: 移动副 (mm，不是弧度!)
Link(6).th = th5 * pi / 180;  % 关节5: 旋转副
Link(7).th = th6 * pi / 180;  % 关节6: 旋转副
Link(8).th = th7 * pi / 180;  % 关节7: 旋转副

% 计算D-H变换
for i = 1:8
    Matrix_DH_Ln(i);
end

% 累积变换
for i = 2:8
    Link(i).A = Link(i-1).A * Link(i).A;
    Link(i).p = Link(i).A(1:3, 4);
    Link(i).n = Link(i).A(1:3, 1);
    Link(i).o = Link(i).A(1:3, 2);
    Link(i).a = Link(i).A(1:3, 3);
    Link(i).R = [Link(i).n, Link(i).o, Link(i).a];
end

% 计算雅可比矩阵
% 旋转副的雅可比列向量: [cross(a, pe - pn); a]
% 移动副的雅可比列向量: [a; 0; 0; 0] (线速度沿Z轴，角速度为0)
for n = 1:jsize
    a = Link(n).R * Link(n).az;  % 关节n的Z轴方向(在基坐标系中)
    pe = Link(7).p(1:3);  % 末端位置 (只取前3个元素)
    pn = Link(n).p(1:3);  % 关节n位置 (只取前3个元素)

    if n == 4
        % 关节4是移动副: 线速度沿Z轴，角速度为零
        J(:, n) = [a; 0; 0; 0];
    else
        % 旋转副: 线速度 = omega x r, 角速度 = a
        J(:, n) = [cross(a, pe - pn); a];
    end
end
