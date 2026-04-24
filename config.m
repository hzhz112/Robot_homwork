%% ========== 机械臂配置 ==========
ToRad = pi/180;
ToDeg = 180/pi;
UZ = [0 0 1]';
Link= struct('name','Body' , 'th',  0, 'dz', 0, 'dx', 0, 'alf',90*ToRad,'az',UZ);     % az 
Link(1) = struct('name','J1' , 'th',  0*ToRad, 'dz', 0, 'dx', 0, 'alf',0,'az',UZ);        
Link(2) = struct('name','J2' , 'th',  90*ToRad, 'dz', 0, 'dx', 0, 'alf',90*ToRad,'az',UZ);       
Link(3) = struct('name','J3' , 'th',  90*ToRad, 'dz', 0, 'dx', 400, 'alf',0*ToRad,'az',UZ);
Link(4) = struct('name','J4' , 'th', -90*ToRad, 'dz', 0, 'dx', 0, 'alf',-90*ToRad,'az',UZ);          
Link(5) = struct('name','J5' , 'th',   0*ToRad, 'dz', 0, 'dx', 0, 'alf',0*ToRad,'az',UZ);          
Link(6) = struct('name','J6' , 'th',   0*ToRad, 'dz', 300, 'dx', 0, 'alf',90*ToRad,'az',UZ);  
Link(7) = struct('name','J7' , 'th',   0*ToRad, 'dz', 300, 'dx', 0, 'alf',90*ToRad,'az',UZ); 
Link(8) = struct('name','end', 'th',   0, 'dz', 200, 'dx', 0, 'alf',0*ToRad,'az',UZ);   %7 TO 8

%% 圆柱体参数
L = 4000;      % 长度 
D = 2000;      % 直径
R = D / 2;     % 半径


%% 关节角度限制 (deg)
% q_min = [-180, -90, -90, 50, -180, -180, -180];
% q_max = [180,   90,  90, 1350,  180,  180,  180];

q_min = [-180,   0, -225,   50, -180, -180, -180];
q_max = [ 180,  180,  45, 1600,  180,  180,  180];