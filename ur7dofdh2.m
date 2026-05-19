function ur7dofdh2(th0,d0,th1,th2,th3,th4,d1,th5,th6,fcla)
% close all
global pose_end
global Link

Build_Kinova_7dof;
radius    = 25;  %25
len       = 60;  %60
joint_col = 0;

plot3(0,0,0,'ro'); 
  Link(1).th=th0*pi/180;
  Link(1).dx=d0;
  Link(2).th= th1*pi/180;
  Link(3).th=th2*pi/180;
  Link(4).th=th3*pi/180;
  Link(6).dz=d1;
  Link(5).th=th4*pi/180;
  Link(7).th=th5*pi/180;
  Link(8).th=th6*pi/180;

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
       plot3(Link(i).p(1),Link(i).p(2),Link(i).p(3),'rx');hold on;
      if i<=8
          DrawCylinder(Link(i-1).p, Link(i-1).R * Link(i).az, radius,len, joint_col); hold on;
      end 
end
%末端位姿
eul = rotm2eul(Link(8).R, 'ZYX'); % ZYX欧拉角 [yaw, pitch, roll]
pose_end = [Link(8).p(1:3); eul(:)];
axis([-3000,2900,-3000,2900,-3000,3000]);
xlabel('x');
ylabel('y'); 
zlabel('z');
grid on;
drawnow;
if(fcla)
    cla;
end








