   
ToDeg = 180/pi;
ToRad = pi/180;
UX = [1 0 0]';
UY = [0 1 0]';
UZ = [0 0 1]';


Link = struct('name', 'Body', 'th', 0, 'dz', 0, 'dx', 0, 'alf', 0*ToRad, 'az', UZ);     % az
Link(1) = struct('name', 'Base', 'th', 0*ToRad, 'dz', 0, 'dx', 0, 'alf', 0*ToRad, 'az', UZ);   
Link(2) = struct('name', 'J1', 'th', 0*ToRad, 'dz', 200.25, 'dx', 0, 'alf', 90*ToRad, 'az', UZ); 
Link(3) = struct('name', 'J2', 'th', 90*ToRad, 'dz', 0, 'dx', 956.25, 'alf', 0*ToRad, 'az', UZ); 
Link(4) = struct('name', 'J3', 'th', 0*ToRad, 'dz', 0, 'dx', 882, 'alf', 0*ToRad, 'az', UZ); 
Link(5) = struct('name', 'J4', 'th', 0*ToRad, 'dz', 245.25, 'dx', 0, 'alf', 0*ToRad, 'az', UZ); 
Link(6) = struct('name', 'J5', 'th', -90*ToRad, 'dz', 245.25, 'dx', 0, 'alf', -90*ToRad, 'az', UZ);    
Link(7) = struct('name', 'J6', 'th', 0*ToRad, 'dz', 211.5, 'dx', 0, 'alf', 90*ToRad, 'az', UZ);          
Link(8) = struct('name', 'J7', 'th', 0*ToRad, 'dz', 184.5, 'dx', 0, 'alf', 0*ToRad, 'az', UZ); 


   %  Link= struct('name','Body' , 'th',  0, 'dz', 0, 'dx', 0, 'alf',0*ToRad,'az',UZ);     % az
   % Link(1)= struct('name','Base' , 'th',  0*ToRad, 'dz', 0, 'dx', 0, 'alf',0*ToRad,'az',UZ);   
   % Link(2)= struct('name','J1' , 'th',  0*ToRad, 'dz', 600, 'dx', 0, 'alf',0*ToRad,'az',UZ); %伸缩关节
   % Link(3)= struct('name','J2' , 'th',  0*ToRad, 'dz', 0, 'dx', 0, 'alf',90*ToRad,'az',UZ); 
   % Link(4) = struct('name','J3' , 'th',  90*ToRad, 'dz', 0, 'dx',700, 'alf',0*ToRad,'az',UZ); 
   % Link(5) = struct('name','J4 ' , 'th', 0*ToRad, 'dz', 0, 'dx',600, 'alf',0*ToRad,'az',UZ);
   % Link(6) = struct('name','J5 ' , 'th', -90*ToRad, 'dz', 200, 'dx',0, 'alf',-90*ToRad,'az',UZ);
   % Link(7) = struct('name','J6' , 'th',  0*ToRad, 'dz',90, 'dx', 0, 'alf',90*ToRad,'az',UZ);          
   % Link(8) = struct('name','J7' , 'th', 0*ToRad, 'dz',90, 'dx', 0, 'alf',0*ToRad,'az',UZ); 

%    Link = struct('name', 'Body', 'th', 0, 'dz', 0, 'dx', 0, 'alf', 0*ToRad, 'az', UZ);     % az
% Link(1) = struct('name', 'Base', 'th', 0*ToRad, 'dz', 0, 'dx', 0, 'alf', 0*ToRad, 'az', UZ);   
% Link(2) = struct('name', 'J1', 'th', 0*ToRad, 'dz', 300.25, 'dx', 0, 'alf', 90*ToRad, 'az', UZ); 
% Link(3) = struct('name', 'J2', 'th', 90*ToRad, 'dz', 0, 'dx', 600, 'alf', 0*ToRad, 'az', UZ); 
% Link(4) = struct('name', 'J3', 'th', 0*ToRad, 'dz', 0, 'dx', 600, 'alf', 0*ToRad, 'az', UZ); 
% Link(5) = struct('name', 'J4', 'th', 0*ToRad, 'dz', 345.25, 'dx', 0, 'alf', 0*ToRad, 'az', UZ); 
% Link(6) = struct('name', 'J5', 'th', -90*ToRad, 'dz', 345.25, 'dx', 0, 'alf', -90*ToRad, 'az', UZ);    
% Link(7) = struct('name', 'J6', 'th', 0*ToRad, 'dz', 100.5, 'dx', 0, 'alf', 90*ToRad, 'az', UZ);          
% Link(8) = struct('name', 'J7', 'th', 0*ToRad, 'dz', 100.5, 'dx', 0, 'alf', 0*ToRad, 'az', UZ); 