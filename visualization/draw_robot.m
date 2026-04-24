function h = draw_robot(q, T_base, ax, fcla)
% draw_robot - 绘制7自由度机械臂
% 输入:
%   q      - 关节变量数组 [q1,q2,q3,q4,q5,q6,q7] (deg或mm)
%   T_base - 基座安装变换矩阵 (4x4)
%   ax     - 坐标轴句柄
%   fcla   - 是否清除 axes (true/false)
% 输出:
%   h      - 图形句柄

global Link

ToRad = pi/180;
ToDeg = 180/pi;

%% 构建机械臂DH参数
Build_7DOFRobot_Lnya;

%% 关节变量赋值
% q(1:3,5:7) 是旋转关节 (deg -> rad)
% q(4) 是伸缩关节 (mm -> 直接赋值给 Link(5).dz)
Link(2).th = q(1) * ToRad;
Link(3).th = q(2) * ToRad;
Link(4).th = q(3) * ToRad;
Link(5).th = 0 * ToRad;          % 第4关节是虚拟旋转关节(辅助计算)
Link(6).th = q(5) * ToRad;
Link(7).th = q(6) * ToRad;
Link(8).th = q(7) * ToRad;

% 伸缩关节 (第4轴 = Link(5).dz)
Link(5).dz = q(4);               % q(4) 是伸缩量 (mm)

%% 计算各关节DH矩阵
for i = 1:8
    Matrix_DH_Ln(i);
end

%% 应用基座变换 - 将T_base应用到Link(2)
% Link(1)保持为原点, Link(2)及后续关节从T_base位置开始
Link(1).A = T_base * Link(1).A;
Link(1).p = Link(1).A(:,4);
Link(1).n = Link(1).A(:,1);
Link(1).o = Link(1).A(:,2);
Link(1).a = Link(1).A(:,3);
Link(1).R = [Link(1).n(1:3), Link(1).o(1:3), Link(1).a(1:3)];
%% 累积变换计算
for i = 2:8
    Link(i).A = Link(i-1).A * Link(i).A;
    Link(i).p = Link(i).A(:,4);
    Link(i).n = Link(i).A(:,1);
    Link(i).o = Link(i).A(:,2);
    Link(i).a = Link(i).A(:,3);
    Link(i).R = [Link(i).n(1:3), Link(i).o(1:3), Link(i).a(1:3)];
end

%% 绘制机械臂（使用与DHfk7Dof_Lnya相同的方式）
radius    = 30;
len       = 150;
joint_col = 0;

% 绘制基座点
plot3(ax, Link(1).p(1), Link(1).p(2), Link(1).p(3), 'ro');

for i = 2:8
    % 绘制连杆连接线
    Connect3D(Link(i-1).p, Link(i).p, 'b', 2);
    hold(ax, 'on');

    % 绘制关节圆柱体
    if i < 9
        DrawCylinder(Link(i-1).p, Link(i-1).R * Link(i).az, radius, len, joint_col);
        hold(ax, 'on');
    end

    % 绘制末端执行器坐标系
    if i == 8
        axis_len = 100;
        P = Link(8).p;
        X_dir = Link(8).R(:,1);
        Y_dir = Link(8).R(:,2);
        Z_dir = Link(8).R(:,3);

        quiver3(ax, P(1), P(2), P(3), X_dir(1)*axis_len, X_dir(2)*axis_len, X_dir(3)*axis_len, 'r', 'LineWidth', 2.5, 'MaxHeadSize', 0.5);
        quiver3(ax, P(1), P(2), P(3), Y_dir(1)*axis_len, Y_dir(2)*axis_len, Y_dir(3)*axis_len, 'g', 'LineWidth', 2.5, 'MaxHeadSize', 0.5);
        quiver3(ax, P(1), P(2), P(3), Z_dir(1)*axis_len, Z_dir(2)*axis_len, Z_dir(3)*axis_len, 'b', 'LineWidth', 2.5, 'MaxHeadSize', 0.5);

        text(ax, P(1), P(2), P(3)+30, 'End(8)', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'k');
    end
end

%% 是否清除
if fcla
    cla(ax);
end

h = [];
end