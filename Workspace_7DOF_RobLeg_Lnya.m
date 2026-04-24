close all;
clear;
ToRad = pi/180;
global Link
Build_7DOFRobot_Lnya;

n = 50000;
x = zeros(1, n);
y = zeros(1, n);
z = zeros(1, n);

fprintf('开始计算工作空间 (Monte Carlo, %d 点)...\n', n);

for j = 1:n
    th1 = 0 + 180 * rand;
    th2 = 0 + 180 * rand;
    th3 = 0 + 180 * rand;
    th4 = 0 + 1500 * rand;
    th5 = 0 + 180 * rand;
    th6 = 0 + 180 * rand;
    th7 = 0 + 180 * rand;

    Link(2).th = th1 * ToRad;
    Link(3).th = th2 * ToRad;
    Link(4).th = th3 * ToRad;
    Link(5).th = 0;
    Link(6).th = th5 * ToRad;
    Link(7).th = th6 * ToRad;
    Link(8).th = th7 * ToRad;

    Link(5).dz = th4;

    for i = 1:8
        Matrix_DH_Ln(i);
    end

    for i = 2:8
        Link(i).A = Link(i-1).A * Link(i).A;
        Link(i).p = Link(i).A(:,4);
    end

    x(j) = Link(8).p(1);
    y(j) = Link(8).p(2);
    z(j) = Link(8).p(3);

    if mod(j, 5000) == 0
        fprintf('进度: %d / %d\n', j, n);
    end
end

fprintf('计算完成!\n');

figure('Color', [1 1 1]);
plot3(x, y, z, 'b.', 'MarkerSize', 2);
grid on;
axis equal;
xlabel('X (mm)');
ylabel('Y (mm)');
zlabel('Z (mm)');
title('7DOF Robot Leg Workspace (Monte Carlo)');
view(134, 12);

fprintf('\n工作空间范围:\n');
fprintf('X: [%.1f, %.1f] mm\n', min(x), max(x));
fprintf('Y: [%.1f, %.1f] mm\n', min(y), max(y));
fprintf('Z: [%.1f, %.1f] mm\n', min(z), max(z));
