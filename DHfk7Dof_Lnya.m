 function pic=DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6,th7,fcla)
% close all

global Link

Build_7DOFRobot_Lnya;
radius    = 50;
len       = 200;
joint_col = 0;

 plot3(0,0,0,'ro');

 Link(2).th=th1*pi/180;
 Link(3).th=th2*pi/180;
 Link(4).th=th3*pi/180;
 Link(5).th=0*pi/180;
 Link(6).th=th5*pi/180;
 Link(7).th=th6*pi/180;
 Link(8).th=th7*pi/180;

 Link(5).dz=th4;

p0=[0,0,0]';

for i=1:8
    Matrix_DH_Ln(i);
end

for i=2:8
    
    Link(i).A=Link(i-1).A*Link(i).A;
    Link(i).p= Link(i).A(:,4);
    Link(i).n= Link(i).A(:,1);
    Link(i).o= Link(i).A(:,2);
    Link(i).a= Link(i).A(:,3);
    Link(i).R=[Link(i).n(1:3),Link(i).o(1:3),Link(i).a(1:3)];
    
    Connect3D(Link(i-1).p,Link(i).p,'b',2); hold on;
     if i<9
        DrawCylinder(Link(i-1).p, Link(i-1).R * Link(i).az, radius,len, joint_col); hold on;
     end


    if i == 8
        axis_len = 100; % 坐标轴显示的长度，你可以根据图表比例自行调大或调小
        P = Link(8).p;          % 末端原点坐标
        X_dir = Link(8).R(:,1); % 旋转矩阵第一列为 X 轴方向
        Y_dir = Link(8).R(:,2); % 旋转矩阵第二列为 Y 轴方向
        Z_dir = Link(8).R(:,3); % 旋转矩阵第三列为 Z 轴方向
        
        % 画 X 轴 (红色)
        quiver3(P(1), P(2), P(3), X_dir(1)*axis_len, X_dir(2)*axis_len, X_dir(3)*axis_len, 'r', 'LineWidth', 2.5, 'MaxHeadSize', 0.5);
        % 画 Y 轴 (绿色)
        quiver3(P(1), P(2), P(3), Y_dir(1)*axis_len, Y_dir(2)*axis_len, Y_dir(3)*axis_len, 'g', 'LineWidth', 2.5, 'MaxHeadSize', 0.5);
        % 画 Z 轴 (蓝色)
        quiver3(P(1), P(2), P(3), Z_dir(1)*axis_len, Z_dir(2)*axis_len, Z_dir(3)*axis_len, 'b', 'LineWidth', 2.5, 'MaxHeadSize', 0.5);
        
        % 可选：在末端加个文字标签，方便识别
        text(P(1), P(2), P(3)+30, 'End(8)', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'k');
    end
end

grid on;
view(134,12);
axis([-2000,2000,-2000,2000,-2000,2000]);
xlabel('x');
ylabel('y');
zlabel('z');
drawnow;
pic=getframe;
if(fcla)
    cla;
end


