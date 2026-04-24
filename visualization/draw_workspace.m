function h = draw_workspace(L, R, ax)
% draw_workspace - 绘制空间站圆柱体工作区
% 输入:
%   L  - 圆柱体长度 (mm)
%   R  - 圆柱体半径 (mm)
%   ax - 坐标轴句柄
% 输出:
%   h  - 图形句柄

%% 颜色定义 (透明浅蓝色)
light_blue = [135, 206, 250] / 255;
dark_blue = [70, 130, 180] / 255;

%% 圆柱面坐标
theta = linspace(0, 2*pi, 50);
phi = linspace(0, L, 30);
[Theta, Phi] = meshgrid(theta, phi);

X_cyl = Phi;
Y_cyl = R * cos(Theta);
Z_cyl = R * sin(Theta);

%% 绘制圆柱体侧面
hsurf = surf(ax, X_cyl, Y_cyl, Z_cyl, ...
    'FaceColor', light_blue, ...
    'EdgeColor', 'none', ...
    'FaceAlpha', 0.2);

%% 左端面 (X = 0)
[Theta_f, Rho] = meshgrid(theta, linspace(0, R, 20));
X_left = zeros(size(Theta_f));
Y_left = Rho .* cos(Theta_f);
Z_left = Rho .* sin(Theta_f);
surf(ax, X_left, Y_left, Z_left, ...
    'FaceColor', light_blue, ...
    'EdgeColor', dark_blue, ...
    'FaceAlpha', 0.5);

%% 右端面 (X = L)
X_right = L * ones(size(Theta_f));
Y_right = Rho .* cos(Theta_f);
Z_right = Rho .* sin(Theta_f);
surf(ax, X_right, Y_right, Z_right, ...
    'FaceColor', light_blue, ...
    'EdgeColor', dark_blue, ...
    'FaceAlpha', 0.5);

%% 绘制圆柱母线 (辅助显示三维结构)
for ang = [0, pi/2, pi, 3*pi/2]
    plot3(ax, [0, L], [R*cos(ang), R*cos(ang)], [R*sin(ang), R*sin(ang)], ...
        'Color', dark_blue, 'LineWidth', 1, 'LineStyle', '--');
end

%% ========== 新增：绘制底部滑轨 ==========
% 滑轨位于圆柱正底部：Y = 0, Z = -R，从 X = 0 延伸到 X = L
% 用一条线宽为 5 的纯黑直线代表
plot3(ax, [0, L], [0, 0], [-R, -R], 'k', 'LineWidth', 5);

%% 绘制世界坐标系基准 (RGB: X红 Y绿 Z蓝)
axis_len = max(L, 2*R) * 0.15;
quiver3(ax, 0, 0, 0, axis_len, 0, 0, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5); hold(ax, 'on');
quiver3(ax, 0, 0, 0, 0, axis_len, 0, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.5);
quiver3(ax, 0, 0, 0, 0, 0, axis_len, 'b', 'LineWidth', 2, 'MaxHeadSize', 0.5);

%% 标注坐标轴
text(ax, axis_len*1.1, 0, 0, 'X', 'Color', 'r', 'FontSize', 12, 'FontWeight', 'bold');
text(ax, 0, axis_len*1.1, 0, 'Y', 'Color', 'g', 'FontSize', 12, 'FontWeight', 'bold');
text(ax, 0, 0, axis_len*1.1, 'Z', 'Color', 'b', 'FontSize', 12, 'FontWeight', 'bold');

h = hsurf;
end