close all;
clear;


ToDeg = 180/pi;
ToRad = pi/180;

global Link


th1=0;
th2=0;
th3=0;
th4=300;
th5=0;
th6=0;
th7=0;
DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6,th7,0);
view(134,12);
pause;
stp=30;
% 
%% 关节转动范围测试
 % joint1
% for i=0:stp:180
%    DHfk7Dof_Lnya(th1+i,th2,th3,th4,th5,th6,th7,1);
% end
% for i=180:-stp:0
%     if i==0
%       DHfk7Dof_Lnya(th1+i,th2,th3,th4,th5,th6,th7,0);
%     else
%       DHfk7Dof_Lnya(th1+i,th2,th3,th4,th5,th6,th7,1);
%     end
% end
% %%joint2
% 
% 
% for i=0:stp:180
%    DHfk7Dof_Lnya(th1,th2+i,th3,th4,th5,th6,th7,1);
% end
% for i=180:-stp:0
%     if i==0
%       DHfk7Dof_Lnya(th1,th2+i,th3,th4,th5,th6,th7,0);
%     else
%       DHfk7Dof_Lnya(th1,th2+i,th3,th4,th5,th6,th7,1);
%     end
% end
% 
% %%joint3
% 
% 
% for i=0:stp:180
%   DHfk7Dof_Lnya(th1,th2,th3+i,th4,th5,th6,th7,1);
% end
% for i=180:-stp:0
%     if i==0
%       DHfk7Dof_Lnya(th1,th2,th3+i,th4,th5,th6,th7,0);
% 
%     else
%       DHfk7Dof_Lnya(th1,th2,th3+i,th4,th5,th6,th7,1);
%     end 
% end
% 
% %% 关节4: 移动副 (Prismatic Joint) - 伸缩范围100到300mm
% for i=0:50:1400
%   DHfk7Dof_Lnya(th1,th2,th3,th4+i,th5,th6,th7,1);
% end
% for i=1400:-50:0
%     if i==0
%       DHfk7Dof_Lnya(th1,th2,th3,th4+i,th5,th6,th7,0);
% 
%     else
%       DHfk7Dof_Lnya(th1,th2,th3,th4+i,th5,th6,th7,1);
%     end 
% end
% %关节5
% for i=0:stp:180
%   DHfk7Dof_Lnya(th1,th2,th3,th4,th5+i,th6,th7,1);
% end
% for i=180:-stp:0
%     if i==0
%       DHfk7Dof_Lnya(th1,th2,th3,th4,th5+i,th6,th7,0);
% 
%     else
%       DHfk7Dof_Lnya(th1,th2,th3,th4,th5+i,th6,th7 ,1);
%     end 
% end
% %关节6
% for i=0:stp:180
%   DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6+i,th7 ,1);
% end
% for i=180:-stp:0
%     if i==0
%       DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6+i,th7,0);
%     else
%       DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6+i,th7,1);
%     end
% end
% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%Joint2
% 
% %关节7
% for i=0:stp:180
%   DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6,th7+i,1);
% end
% for i=180:-stp:0
%     if i==0
%       DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6,th7+i,0);
%     else
%       DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6,th7+i,1);
%     end
% end



% 微分运动测试雅可比矩阵

th1=0;
th2=0;
th3=0;
th4=300;
th5=0;
th6=0;
th7=0;
cla;

for  i=1:20
    DHfk7Dof_Lnya(th1,th2,th3,th4,th5,th6,th7,0);
    J=Jacobian7DoF_Ln(th1,th2,th3,th4,th5,th6,th7);
    dD=[10 0 0 0 0 0]';
    dth=pinv(J)*dD;
    th1=th1+dth(1)/pi*180;
    th2=th2+dth(2)/pi*180;
    th3=th3+dth(3)/pi*180;
    th4=th4+dth(4)/pi*180;
    th5=th5+dth(5)/pi*180;
    th6=th6+dth(6)/pi*180;
    th7=th7+dth(7)/pi*180;
end



