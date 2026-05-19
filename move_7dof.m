close all;
clear;

figure; 
d1=109;
th1=0;
th2=0;
th3=0;
th4=0;
th5=0;
th6=0;
stp=25;
dtime=0.02;
ur7dofdh(th1,th2,th3,th4,d1,th5,th6,0); 

pause;hold off;

for th=0:stp:178
  ur7dofdh(th,th2,th3,th4,d1,th5,th6,1); 
end
for th=178:-stp:-178
  ur7dofdh(th,th2,th3,th4,d1,th5,th6,1); 
end

for th=-178:stp:0
    if th~=0
       ur7dofdh(th,th2,th3,th4,d1,th5,th6,1); 
    else
       ur7dofdh(th,th2,th3,th4,d1,th5,th6,0);
    end
end


for th=0:stp:178
  ur7dofdh(th1,th,th3,th4,d1,th5,th6,1); 
end
for th=178:-stp:-178
   ur7dofdh(th1,th,th3,th4,d1,th5,th6,1); 
end

for th=-178:stp:0
    if th~=0
  ur7dofdh(th1,th,th3,th4,d1,th5,th6,1); 
    else
     ur7dofdh(th1,th,th3,th4,d1,th5,th6,0); 
    end
end


for th=0:stp:178
   ur7dofdh(th1,th2,th,th4,d1,th5,th6,1); 
end
for th=178:-stp:-178
    ur7dofdh(th1,th2,th,th4,d1,th5,th6,1);  
end

for th=-178:stp:0
    if th~=0
     ur7dofdh(th1,th2,th,th4,d1,th5,th6,1); 
    else
         ur7dofdh(th1,th2,th,th4,d1,th5,th6,0);  
    end
end


for th=0:stp:178
   ur7dofdh(th1,th2,th3,th,d1,th5,th6,1); 
end
for th=178:-stp:-178

  ur7dofdh(th1,th2,th3,th,d1,th5,th6,1); 
end

for th=-178:stp:0
    if th~=0
       ur7dofdh(th1,th2,th3,th,d1,th5,th6,1);
    else
      ur7dofdh(th1,th2,th3,th,d1,th5,th6,0);  
    end
end



for d=109:stp:800
    ur7dofdh(th1,th2,th3,th4,d,th5,th6,1);
end
for d=800:-stp:109
    if d~=109
    ur7dofdh(th1,th2,th3,th4,d,th5,th6,1);
    else
    ur7dofdh(th1,th2,th3,th4,d,th5,th6,0);
    end
end

% for th=-110:stp:0
%     if th~=0
%        kinovaDH(th1,th2,th3,th,th5,th6,1); 
%     else
%        kinovaDH(th1,th2,th3,th,th5,th6,0);   
%     end
% end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%Joint5
for th=0:stp:178
 ur7dofdh(th1,th2,th3,th4,d1,th,th6,1);
end
for th=178:-stp:-178
     ur7dofdh(th1,th2,th3,th4,d1,th,th6,1);
end

for th=-178:stp:0
    if th~=0
     ur7dofdh(th1,th2,th3,th4,d1,th,th6,1);
    else
       ur7dofdh(th1,th2,th3,th4,d1,th,th6,0);
    end
end

for th=0:stp:360
   ur7dofdh(th1,th2,th3,d1,th4,th5,th,1);
end
for th=360:-stp:-360
   ur7dofdh(th1,th2,th3,d1,th4,th5,th,1);
end

for th=-360:stp:360
    if th~=0
        ur7dofdh(th1,th2,th3,d1,th4,th5,th,1);
    else
       ur7dofdh(th1,th2,th3,d1,th4,th5,th,0);
    end
end



