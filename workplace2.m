close all;
% A(1:90)=struct('cdata',[],'colormap',[]);
clear;

global Link
Build_Kinova_7dof;

th=[0,0,0,0,0,0];
grid on;

for th1=5:4:175
    for th2= 5:14:175
        for th3=-170:24:170

             % for th4=-100:70:170
             %     for th5=-100:50:100
             %        for th6=-226:50:226                       
                            Link(2).th=0*pi+th1*pi/180; 
                            Link(3).th=0.5*pi+th2*pi/180;
                            Link(4).th=0*pi+th3*pi/180; fprintf('%d %d %d  \n',[th1,th2,th3]');
                            Link(5).th=-0.5*pi/180;
                            Link(6).th=0*pi/180;
                            Link(7).th=0*pi/180;
%                         Link(4).th=th4*pi/180;
%                         Link(5).th=th5*pi/180; fprintf('%d %d %d %d %d  \n',[th1,th2,th3,th4,th5]');
%                         Link(6).th=th6*pi/180; fprintf('%d %d %d %d %d %d
%                         \n',[th1,th2,th3,th4,th5,th6]');
                        for i=1:7
                            Matrix_DH_Ln(i);
                        end
                        for i=2:7
                            Link(i).A=Link(i-1).A*Link(i).A;
                            Link(i).p= Link(i).A(:,4); 
                        end
                        grid on;  
                        plot3(Link(7).p(1),Link(7).p(2),Link(7).p(3),'r*');pause(0.0001);hold on;
             %         end
             %    end
             % end
        end
    end
end

  