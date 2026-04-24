function [obstacles, ball_handles, text_handles] = generate_obstacles(enable_flag, ax, L, R, num_obstacles)
% generate_obstacles 在空间站圆柱体内生成随机球体障碍物，并按尺寸从小到大排序编号
%
% 输入参数:
%   enable_flag   - [布尔值] 是否生成障碍物的开关 (true/false)
%   ax            - [坐标轴句柄] 绘制障碍物的目标图形坐标系
%   L             - [数值] 圆柱体的长度 (限定X轴范围)
%   R             - [数值] 圆柱体的半径 (限定Y-Z平面范围)
%   num_obstacles - [数值] (可选) 生成的障碍物数量，默认为10
%
% 输出参数:
%   obstacles     - 包含生成障碍物信息的结构体数组(按尺寸从小到大排好序)
%   ball_handles  - 球体的图形句柄数组
%   text_handles  - 编号文本的图形句柄数组

if nargin < 5
    num_obstacles = 10;
end

if ~enable_flag
    fprintf('\n[障碍物关闭] 已跳过障碍物生成。\n');
    obstacles = [];
    ball_handles = [];
    text_handles = [];
    return;
end

fprintf('\n[障碍物开启] 生成 %d 个随机球体，并按尺寸【从小到大】排序作为抓取顺序...\n', num_obstacles);

min_diam = 50;
max_diam = 100;
margin = max_diam / 2; % 安全边距

% 1. 第一步：在后台预生成所有球体的数据（先不画图）
raw_obstacles = struct('pos', cell(1, num_obstacles), 'radius', cell(1, num_obstacles));

for i = 1:num_obstacles
    diam = min_diam + (max_diam - min_diam) * rand();
    raw_obstacles(i).radius = diam / 2;

    x_pos = margin + (L - 2*margin) * rand();
    r_pos = (R - margin) * sqrt(rand());
    theta_pos = 2 * pi * rand();

    y_pos = r_pos * cos(theta_pos);
    z_pos = r_pos * sin(theta_pos);

    raw_obstacles(i).pos = [x_pos; y_pos; z_pos];
end

% 2. 第二步：按尺寸（半径）从小到大进行排序
% 提取所有半径组成一个数组
all_radii = [raw_obstacles.radius];
% 对半径进行升序排序，获取排序后的索引 sort_idx
[~, sort_idx] = sort(all_radii, 'ascend');

% 根据排序索引，重新排列结构体数组
obstacles = raw_obstacles(sort_idx);

% 3. 第三步：根据排序后的顺序依次绘制并编号
% 这时的 i=1 就是最小的球，i=10 就是最大的球
ball_handles = gobjects(1, num_obstacles);  % 预分配句柄数组
text_handles = gobjects(1, num_obstacles);

for i = 1:num_obstacles
    pos = obstacles(i).pos;
    r = obstacles(i).radius;

    % 绘制球体
    [x_sph, y_sph, z_sph] = sphere(30);
    ball_handles(i) = surf(ax, x_sph * r + pos(1), ...
                 y_sph * r + pos(2), ...
                 z_sph * r + pos(3), ...
             'FaceColor', [0.8, 0.3, 0.3], ...
             'EdgeColor', 'none', ...
             'FaceAlpha', 0.8);

    % 添加 3D 空间编号文本
    text_handles(i) = text(ax, pos(1), pos(2), pos(3) + r + 20, num2str(i), ...
        'FontSize', 14, ...
        'FontWeight', 'bold', ...
        'Color', 'k', ...
        'HorizontalAlignment', 'center');

    fprintf('  抓取目标 %2d: 半径 %5.1f mm, 位置 [%.1f, %.1f, %.1f]\n', ...
            i, r, pos(1), pos(2), pos(3));
end

% 增加光照效果
camlight(ax, 'headlight');
lighting(ax, 'gouraud');
end