ToDeg = 180/pi;
ToRad = pi/180;
UX = [1 0 0]';
UY = [0 1 0]';
UZ = [0 0 1]';

Link= struct('name','Body' , 'th',  0, 'dz', 0, 'dx', 0, 'alf',90*ToRad,'az',UZ);     % az 
Link(1) = struct('name','J1' , 'th',  0*ToRad, 'dz', 0, 'dx', 0, 'alf',0,'az',UZ);        
Link(2) = struct('name','J2' , 'th',  90*ToRad, 'dz', 0, 'dx', 0, 'alf',90*ToRad,'az',UZ);       
Link(3) = struct('name','J3' , 'th',  90*ToRad, 'dz', 0, 'dx', 300, 'alf',0*ToRad,'az',UZ);
Link(4) = struct('name','J4' , 'th', -90*ToRad, 'dz', 0, 'dx', 0, 'alf',-90*ToRad,'az',UZ);          
Link(5) = struct('name','J5' , 'th',   0*ToRad, 'dz', 0, 'dx', 0, 'alf',0*ToRad,'az',UZ);          
Link(6) = struct('name','J6' , 'th',   0*ToRad, 'dz', 200, 'dx', 0, 'alf',90*ToRad,'az',UZ);  
Link(7) = struct('name','J7' , 'th',   0*ToRad, 'dz', 300, 'dx', 0, 'alf',90*ToRad,'az',UZ); 
Link(8) = struct('name','end', 'th',   0, 'dz', 200, 'dx', 0, 'alf',0*ToRad,'az',UZ);   %7 TO 8